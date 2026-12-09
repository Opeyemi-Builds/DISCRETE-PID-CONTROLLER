// Test harness for the PID controller. Simulates a first-order heater and runs
// four scenarios, each isolating one safeguard:
//
//   1. baseline step response        - does it track at all?
//   2. derivative kick               - D on measurement vs D on error
//   3. anti-windup                   - conditional integration vs none
//   4. sensor noise                  - filtered vs unfiltered D term
//
// Each scenario dumps its time series to testN_*.csv.
//
//   g++ -std=c++17 -Iinclude src/main.cpp src/*.cpp -o pid_sim
//   ./pid_sim

#include "pid/pid_controller.hpp"
#include "sim/csv_writer.hpp"
#include "sim/metrics.hpp"
#include "sim/simulator.hpp"
#include "sim/thermal_plant.hpp"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>

namespace {

// Plant and loop parameters. Everything in seconds, temperatures in degC and
// actuator output in percent.
constexpr double kTs = 0.1;
constexpr double kAmbient = 20.0;
constexpr double kPlantGain = 1.0; // 100 % output settles at ambient + 100 degC
constexpr double kPlantTau = 20.0;

// Tuning shared by all four tests.
constexpr double kKp = 2.0;
constexpr double kKi = 0.1;
constexpr double kKd = 0.5;
constexpr double kTau = 0.5;
constexpr double kMinOut = 0.0;
constexpr double kMaxOut = 100.0;

void print_rule(char c = '=') {
    std::cout << std::string(78, c) << '\n';
}

void print_metrics(const std::string& label, const sim::Metrics& m) {
    std::cout << "  " << std::left << std::setw(26) << label << std::right << std::fixed
              << std::setprecision(2);
    std::cout << " overshoot " << std::setw(7) << m.overshoot_pct << " %"
              << " | settle " << std::setw(6) << m.settling_time << " s"
              << " | peak u " << std::setw(7) << m.peak_output << " %"
              << " | u std " << std::setw(6) << m.output_std << '\n';
}

void run_baseline(std::mt19937& rng) {
    std::cout << "\nTEST 1 - Baseline step response (setpoint 20 -> 60 degC)\n";
    print_rule('-');

    PIDController pid(kKp, kKi, kKd, kTs, kTau, kMinOut, kMaxOut);
    ThermalPlant plant(kPlantGain, kPlantTau, kAmbient, kTs);

    const sim::Scenario scenario{20.0, 60.0, 5.0, 80.0, 0.0};
    const sim::RunResult r = sim::run(pid, plant, scenario, rng);
    const sim::Metrics m = sim::analyse(r, scenario.sp_final, kAmbient, scenario.t_step);

    std::cout << "  rise time (10-90%) : " << m.rise_time << " s\n";
    std::cout << "  overshoot          : " << m.overshoot_pct << " %\n";
    std::cout << "  settling time (2%) : " << m.settling_time << " s\n";
    std::cout << "  steady-state error : " << m.steady_state_error << " degC\n";
    std::cout << "  final output       : " << r.output.back() << " %\n";
    sim::write_csv("test1_baseline.csv", r);
}

void run_derivative_kick(std::mt19937& rng) {
    std::cout << "\nTEST 2 - Derivative kick (setpoint step 20 -> 30 degC at t = 10 s)\n";
    print_rule('-');

    // The derivative filter is disabled in BOTH controllers here so that the
    // only difference between them is the derivative source. The filter is
    // validated separately in Test 4. The step is kept small enough that
    // neither controller saturates, so the kick is not clipped by the
    // actuator limit.
    const sim::Scenario scenario{20.0, 30.0, 10.0, 60.0, 0.0};

    PIDController naive(kKp, kKi, kKd, kTs, 0.0, kMinOut, kMaxOut);
    naive.setDerivativeOnMeasurement(false);
    ThermalPlant plant_a(kPlantGain, kPlantTau, kAmbient, kTs);
    const sim::RunResult r_naive = sim::run(naive, plant_a, scenario, rng);

    PIDController ours(kKp, kKi, kKd, kTs, 0.0, kMinOut, kMaxOut);
    ThermalPlant plant_b(kPlantGain, kPlantTau, kAmbient, kTs);
    const sim::RunResult r_ours = sim::run(ours, plant_b, scenario, rng);

    auto peak_after_step = [&](const sim::RunResult& r) {
        double peak = 0.0;
        for (std::size_t k = 0; k < r.t.size(); ++k) {
            if (r.t[k] >= scenario.t_step && r.t[k] <= scenario.t_step + 1.0)
                peak = std::max(peak, r.output[k]);
        }
        return peak;
    };
    const double peak_naive = peak_after_step(r_naive);
    const double peak_ours = peak_after_step(r_ours);

    std::cout << "  derivative on error       : peak output " << peak_naive << " %\n";
    std::cout << "  derivative on measurement : peak output " << peak_ours << " %\n";
    std::cout << "  kick reduction            : "
              << (peak_naive > 0.0 ? (1.0 - peak_ours / peak_naive) * 100.0 : 0.0) << " %\n";

    sim::write_csv("test2_derivative_kick.csv", r_ours,
                   {{"output_naive", r_naive.output},
                    {"measurement_naive", r_naive.measurement}});
}

void run_anti_windup(std::mt19937& rng) {
    std::cout << "\nTEST 3 - Anti-windup (setpoint 20 -> 110 degC, actuator saturates at 100 %)\n";
    print_rule('-');

    // The setpoint is reachable (steady-state demand is 90 %), but the
    // proportional term alone demands 180 % at the instant of the step, so
    // the actuator stays pinned at 100 % for roughly 45 s. That is exactly
    // the window in which a naive integrator winds up.
    const sim::Scenario scenario{20.0, 110.0, 5.0, 200.0, 0.0};

    PIDController windup(kKp, kKi, kKd, kTs, kTau, kMinOut, kMaxOut);
    windup.setAntiWindupEnabled(false);
    ThermalPlant plant_a(kPlantGain, kPlantTau, kAmbient, kTs);
    const sim::RunResult r_windup = sim::run(windup, plant_a, scenario, rng);

    PIDController clamped(kKp, kKi, kKd, kTs, kTau, kMinOut, kMaxOut);
    ThermalPlant plant_b(kPlantGain, kPlantTau, kAmbient, kTs);
    const sim::RunResult r_clamped = sim::run(clamped, plant_b, scenario, rng);

    const sim::Metrics m_windup =
        sim::analyse(r_windup, scenario.sp_final, kAmbient, scenario.t_step);
    const sim::Metrics m_clamped =
        sim::analyse(r_clamped, scenario.sp_final, kAmbient, scenario.t_step);

    print_metrics("no anti-windup", m_windup);
    print_metrics("conditional integration", m_clamped);
    std::cout << "  overshoot reduction       : "
              << (m_windup.overshoot_pct > 0.0
                      ? (1.0 - m_clamped.overshoot_pct / m_windup.overshoot_pct) * 100.0
                      : 0.0)
              << " %\n";

    sim::write_csv("test3_antiwindup.csv", r_clamped,
                   {{"output_no_antiwindup", r_windup.output},
                    {"measurement_no_antiwindup", r_windup.measurement}});
}

void run_noise(std::mt19937& rng) {
    std::cout << "\nTEST 4 - Sensor noise (Gaussian, sigma = 0.5 degC, setpoint 60 degC)\n";
    print_rule('-');

    const sim::Scenario scenario{20.0, 60.0, 5.0, 80.0, 0.5};

    PIDController unfiltered(kKp, kKi, kKd, kTs, 0.0, kMinOut, kMaxOut);
    ThermalPlant plant_a(kPlantGain, kPlantTau, kAmbient, kTs);
    const sim::RunResult r_unf = sim::run(unfiltered, plant_a, scenario, rng);

    PIDController filtered(kKp, kKi, kKd, kTs, kTau, kMinOut, kMaxOut);
    ThermalPlant plant_b(kPlantGain, kPlantTau, kAmbient, kTs);
    const sim::RunResult r_filt = sim::run(filtered, plant_b, scenario, rng);

    const sim::Metrics m_unf = sim::analyse(r_unf, scenario.sp_final, kAmbient, scenario.t_step);
    const sim::Metrics m_filt = sim::analyse(r_filt, scenario.sp_final, kAmbient, scenario.t_step);

    std::cout << "  " << std::left << std::setw(26) << "unfiltered D" << std::right
              << " u std " << std::setw(6) << m_unf.output_std << " %"
              << " | mean |du| " << std::setw(6) << m_unf.mean_abs_du << " %"
              << " | settle " << std::setw(6) << m_unf.settling_time << " s\n";
    std::cout << "  " << std::left << std::setw(26) << "filtered D (tau = 0.5 s)"
              << std::right << " u std " << std::setw(6) << m_filt.output_std << " %"
              << " | mean |du| " << std::setw(6) << m_filt.mean_abs_du << " %"
              << " | settle " << std::setw(6) << m_filt.settling_time << " s\n";
    std::cout << "  chatter reduction         : "
              << (m_unf.output_std > 0.0
                      ? (1.0 - m_filt.output_std / m_unf.output_std) * 100.0
                      : 0.0)
              << " %\n";

    sim::write_csv("test4_noise.csv", r_filt,
                   {{"output_unfiltered", r_unf.output},
                    {"measurement_unfiltered", r_unf.measurement}});
}

} // namespace

int main(int argc, char** argv) {
    int selected = 0; // 0 runs every scenario
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--test" && i + 1 < argc) {
            selected = std::stoi(argv[++i]);
        }
    }

    std::mt19937 rng(12345u); // fixed seed -> reproducible results

    std::cout << std::fixed << std::setprecision(2);
    print_rule();
    std::cout << "  DISCRETE PID CONTROLLER - VALIDATION HARNESS\n";
    std::cout << "  Plant: first-order thermal, gain " << kPlantGain << " degC/%, tau "
              << kPlantTau << " s, ambient " << kAmbient << " degC\n";
    std::cout << "  Sample time Ts = " << kTs << " s | Actuator range [" << kMinOut << ", "
              << kMaxOut << "] %\n";
    print_rule();

    if (selected == 0 || selected == 1) run_baseline(rng);
    if (selected == 0 || selected == 2) run_derivative_kick(rng);
    if (selected == 0 || selected == 3) run_anti_windup(rng);
    if (selected == 0 || selected == 4) run_noise(rng);

    std::cout << '\n';
    print_rule();
    std::cout << "  All scenarios complete. CSV files written to the working directory.\n";
    print_rule();
    return 0;
}
