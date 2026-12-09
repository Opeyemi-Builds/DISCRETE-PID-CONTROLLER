/**
 * @file main.cpp
 * @brief Standalone validation harness for the discrete PID controller.
 *
 * Simulates a first-order thermal plant and runs four scenarios that each
 * isolate one of the controller's features:
 *
 *   Test 1  Baseline step response        - does it track at all?
 *   Test 2  Derivative kick prevention    - derivative on measurement vs error
 *   Test 3  Anti-windup saturation        - conditional integration vs none
 *   Test 4  Sensor noise rejection        - filtered vs unfiltered D term
 *
 * Every scenario writes a CSV file (testN_*.csv) with the full time series.
 *
 * Build:  g++ -std=c++17 main.cpp PIDController.cpp -o pid_sim
 * Run:    ./pid_sim
 */

#include "PIDController.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <vector>

// ===========================================================================
// Simulation constants
// ===========================================================================
namespace {

constexpr double kTs = 0.1;        // Sample period [s]
constexpr double kAmbient = 20.0;  // Ambient temperature [degC]
constexpr double kPlantGain = 1.0; // Steady-state gain [degC per % output]
constexpr double kPlantTau = 20.0; // Plant time constant [s]

// Controller tuning used by every test unless stated otherwise.
constexpr double kKp = 2.0;
constexpr double kKi = 0.1;
constexpr double kKd = 0.5;
constexpr double kTau = 0.5;       // Derivative filter time constant [s]
constexpr double kMinOut = 0.0;    // Actuator lower limit [%]
constexpr double kMaxOut = 100.0;  // Actuator upper limit [%]

// ===========================================================================
// First-order thermal plant
// ===========================================================================
/**
 * Continuous model:  tau_p * dT/dt = K * u - (T - T_ambient)
 *
 * Discretised exactly (zero-order hold), which is unconditionally stable and
 * matches the continuous response at every sample instant:
 *
 *   T[k+1] = T_ss + (T[k] - T_ss) * exp(-Ts / tau_p),   T_ss = T_amb + K*u
 */
class ThermalPlant {
public:
    ThermalPlant(double gain, double tau, double ambient, double ts)
        : gain_(gain), tau_(tau), ambient_(ambient), ts_(ts), temperature_(ambient) {}

    /** @brief Apply a constant input over one sample period; return new temp. */
    double step(double u) {
        const double t_ss = ambient_ + gain_ * u;
        temperature_ = t_ss + (temperature_ - t_ss) * std::exp(-ts_ / tau_);
        return temperature_;
    }

    double temperature() const { return temperature_; }
    void reset() { temperature_ = ambient_; }

private:
    double gain_;
    double tau_;
    double ambient_;
    double ts_;
    double temperature_;
};

// ===========================================================================
// Time-series container and metrics
// ===========================================================================
struct RunResult {
    std::vector<double> t;
    std::vector<double> setpoint;
    std::vector<double> measurement; // noise-free plant output
    std::vector<double> output;      // controller output
};

struct Metrics {
    double overshoot_pct = 0.0;  // Peak beyond setpoint, % of step size
    double rise_time = -1.0;     // 10% -> 90% [s], -1 if never reached
    double settling_time = 0.0;  // Last exit from the +/-2% band [s]
    double steady_state_error = 0.0;
    double peak_output = 0.0;    // max |u| [%]
    double output_std = 0.0;     // std dev of u over the last 20% of the run
    double mean_abs_du = 0.0;    // mean |u[k]-u[k-1]| over the last 20% of the run
};

/**
 * @brief Run one closed-loop simulation.
 * @param pid         Controller (state is reset before the run).
 * @param plant       Plant (state is reset before the run).
 * @param sp_initial  Setpoint before t_step.
 * @param sp_final    Setpoint from t_step onwards.
 * @param t_step      Time of the setpoint step [s].
 * @param t_end       Simulation length [s].
 * @param rng         Random engine for measurement noise.
 * @param noise_sigma Standard deviation of additive Gaussian noise (0 = off).
 */
RunResult simulate(PIDController& pid, ThermalPlant& plant, double sp_initial,
                   double sp_final, double t_step, double t_end, std::mt19937& rng,
                   double noise_sigma) {
    RunResult r;
    pid.reset();
    plant.reset();

    std::normal_distribution<double> noise(0.0, noise_sigma);
    const int steps = static_cast<int>(std::lround(t_end / kTs));

    for (int k = 0; k <= steps; ++k) {
        const double t = k * kTs;
        const double sp = (t < t_step) ? sp_initial : sp_final;

        const double y_true = plant.temperature();
        const double y_meas = y_true + (noise_sigma > 0.0 ? noise(rng) : 0.0);

        const double u = pid.update(sp, y_meas);

        r.t.push_back(t);
        r.setpoint.push_back(sp);
        r.measurement.push_back(y_true);
        r.output.push_back(u);

        plant.step(u);
    }
    return r;
}

/** @brief Compute tracking and actuator metrics for a run. */
Metrics analyse(const RunResult& r, double sp_final, double y_initial, double t_step) {
    Metrics m;
    const double step = sp_final - y_initial;
    const double band = 0.02 * std::fabs(step);

    double y_max = -1e300;
    double t_rise10 = -1.0;
    double t_rise90 = -1.0;

    for (std::size_t k = 0; k < r.t.size(); ++k) {
        if (r.t[k] < t_step) continue;

        y_max = std::max(y_max, r.measurement[k]);

        const double frac = (r.measurement[k] - y_initial) / step;
        if (t_rise10 < 0.0 && frac >= 0.10) t_rise10 = r.t[k];
        if (t_rise90 < 0.0 && frac >= 0.90) t_rise90 = r.t[k];

        if (std::fabs(r.measurement[k] - sp_final) > band) m.settling_time = r.t[k];
    }

    m.overshoot_pct = (step > 0.0) ? std::max(0.0, (y_max - sp_final) / step * 100.0) : 0.0;
    m.rise_time = (t_rise10 >= 0.0 && t_rise90 >= 0.0) ? (t_rise90 - t_rise10) : -1.0;
    m.steady_state_error = std::fabs(r.measurement.back() - sp_final);

    for (double u : r.output) m.peak_output = std::max(m.peak_output, std::fabs(u));

    // Actuator chatter over the last 20% of the run (steady state).
    const std::size_t start = static_cast<std::size_t>(0.8 * r.output.size());
    double sum = 0.0;
    double sum_sq = 0.0;
    double sum_du = 0.0;
    std::size_t n = 0;
    for (std::size_t k = start; k < r.output.size(); ++k) {
        sum += r.output[k];
        sum_sq += r.output[k] * r.output[k];
        if (k > start) sum_du += std::fabs(r.output[k] - r.output[k - 1]);
        ++n;
    }
    if (n > 0) {
        const double mean = sum / static_cast<double>(n);
        m.output_std = std::sqrt(std::max(0.0, sum_sq / static_cast<double>(n) - mean * mean));
        m.mean_abs_du = (n > 1) ? sum_du / static_cast<double>(n - 1) : 0.0;
    }
    return m;
}

// ===========================================================================
// Output helpers
// ===========================================================================
void writeCsv(const std::string& path, const RunResult& r,
              const std::vector<std::string>& extra_headers,
              const std::vector<std::vector<double>>& extra_columns) {
    std::ofstream f(path);
    if (!f) {
        std::cerr << "  [warning] could not open " << path << " for writing\n";
        return;
    }
    f << "time_s,setpoint,measurement,output";
    for (const auto& h : extra_headers) f << ',' << h;
    f << '\n';

    f << std::fixed << std::setprecision(6);
    for (std::size_t k = 0; k < r.t.size(); ++k) {
        f << r.t[k] << ',' << r.setpoint[k] << ',' << r.measurement[k] << ',' << r.output[k];
        for (const auto& col : extra_columns) f << ',' << col[k];
        f << '\n';
    }
    std::cout << "  -> wrote " << path << '\n';
}

void printRule(char c = '=') {
    std::cout << std::string(78, c) << '\n';
}

void printMetrics(const std::string& label, const Metrics& m) {
    std::cout << "  " << std::left << std::setw(26) << label << std::right << std::fixed
              << std::setprecision(2);
    std::cout << " overshoot " << std::setw(7) << m.overshoot_pct << " %"
              << " | settle " << std::setw(6) << m.settling_time << " s"
              << " | peak u " << std::setw(7) << m.peak_output << " %"
              << " | u std " << std::setw(6) << m.output_std << '\n';
}

} // namespace

// ===========================================================================
// Test scenarios
// ===========================================================================
int main() {
    std::mt19937 rng(12345u); // fixed seed -> reproducible results

    std::cout << std::fixed << std::setprecision(2);
    printRule();
    std::cout << "  DISCRETE PID CONTROLLER - VALIDATION HARNESS\n";
    std::cout << "  Plant: first-order thermal, gain " << kPlantGain << " degC/%, tau "
              << kPlantTau << " s, ambient " << kAmbient << " degC\n";
    std::cout << "  Sample time Ts = " << kTs << " s | Actuator range [" << kMinOut << ", "
              << kMaxOut << "] %\n";
    printRule();

    // -----------------------------------------------------------------------
    // TEST 1 - Baseline step response
    // -----------------------------------------------------------------------
    std::cout << "\nTEST 1 - Baseline step response (setpoint 20 -> 60 degC)\n";
    printRule('-');
    {
        PIDController pid(kKp, kKi, kKd, kTs, kTau, kMinOut, kMaxOut);
        ThermalPlant plant(kPlantGain, kPlantTau, kAmbient, kTs);

        const double sp0 = 20.0, sp1 = 60.0, t_step = 5.0, t_end = 80.0;
        RunResult r = simulate(pid, plant, sp0, sp1, t_step, t_end, rng, 0.0);
        Metrics m = analyse(r, sp1, kAmbient, t_step);

        std::cout << "  rise time (10-90%) : " << m.rise_time << " s\n";
        std::cout << "  overshoot          : " << m.overshoot_pct << " %\n";
        std::cout << "  settling time (2%) : " << m.settling_time << " s\n";
        std::cout << "  steady-state error : " << m.steady_state_error << " degC\n";
        std::cout << "  final output       : " << r.output.back() << " %\n";
        writeCsv("test1_baseline.csv", r, {}, {});
    }

    // -----------------------------------------------------------------------
    // TEST 2 - Derivative kick prevention
    // -----------------------------------------------------------------------
    std::cout << "\nTEST 2 - Derivative kick (setpoint step 20 -> 30 degC at t = 10 s)\n";
    printRule('-');
    {
        // The derivative filter is disabled in BOTH controllers here so that the
        // only difference between them is the derivative source. The filter is
        // validated separately in Test 4. The step is kept small enough that
        // neither controller saturates, so the kick is not clipped by the
        // actuator limit.
        const double sp0 = 20.0, sp1 = 30.0, t_step = 10.0, t_end = 60.0;

        // Naive: derivative on error (textbook form).
        PIDController naive(kKp, kKi, kKd, kTs, 0.0, kMinOut, kMaxOut);
        naive.setDerivativeOnMeasurement(false);
        ThermalPlant plant_a(kPlantGain, kPlantTau, kAmbient, kTs);
        RunResult r_naive = simulate(naive, plant_a, sp0, sp1, t_step, t_end, rng, 0.0);

        // Ours: derivative on measurement.
        PIDController ours(kKp, kKi, kKd, kTs, 0.0, kMinOut, kMaxOut);
        ThermalPlant plant_b(kPlantGain, kPlantTau, kAmbient, kTs);
        RunResult r_ours = simulate(ours, plant_b, sp0, sp1, t_step, t_end, rng, 0.0);

        // Peak output in the 1 s window after the step.
        auto peak_after_step = [&](const RunResult& r) {
            double peak = 0.0;
            for (std::size_t k = 0; k < r.t.size(); ++k) {
                if (r.t[k] >= t_step && r.t[k] <= t_step + 1.0)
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

        writeCsv("test2_derivative_kick.csv", r_ours, {"output_naive"}, {r_naive.output});
    }

    // -----------------------------------------------------------------------
    // TEST 3 - Anti-windup under actuator saturation
    // -----------------------------------------------------------------------
    std::cout << "\nTEST 3 - Anti-windup (setpoint 20 -> 110 degC, actuator saturates at 100 %)\n";
    printRule('-');
    {
        // The setpoint is reachable (steady-state demand is 90 %), but the
        // proportional term alone demands 180 % at the instant of the step, so
        // the actuator stays pinned at 100 % for roughly 45 s. That is exactly
        // the window in which a naive integrator winds up.
        const double sp0 = 20.0, sp1 = 110.0, t_step = 5.0, t_end = 200.0;

        // Unclamped integrator: winds up while the heater is pinned at 100 %.
        PIDController windup(kKp, kKi, kKd, kTs, kTau, kMinOut, kMaxOut);
        windup.setAntiWindupEnabled(false);
        ThermalPlant plant_a(kPlantGain, kPlantTau, kAmbient, kTs);
        RunResult r_windup = simulate(windup, plant_a, sp0, sp1, t_step, t_end, rng, 0.0);

        // Conditional integration.
        PIDController clamped(kKp, kKi, kKd, kTs, kTau, kMinOut, kMaxOut);
        ThermalPlant plant_b(kPlantGain, kPlantTau, kAmbient, kTs);
        RunResult r_clamped = simulate(clamped, plant_b, sp0, sp1, t_step, t_end, rng, 0.0);

        Metrics m_windup = analyse(r_windup, sp1, kAmbient, t_step);
        Metrics m_clamped = analyse(r_clamped, sp1, kAmbient, t_step);

        printMetrics("no anti-windup", m_windup);
        printMetrics("conditional integration", m_clamped);
        std::cout << "  overshoot reduction       : "
                  << (m_windup.overshoot_pct > 0.0
                          ? (1.0 - m_clamped.overshoot_pct / m_windup.overshoot_pct) * 100.0
                          : 0.0)
                  << " %\n";

        writeCsv("test3_antiwindup.csv", r_clamped, {"output_no_antiwindup"},
                 {r_windup.output});
    }

    // -----------------------------------------------------------------------
    // TEST 4 - Sensor noise rejection
    // -----------------------------------------------------------------------
    std::cout << "\nTEST 4 - Sensor noise (Gaussian, sigma = 0.5 degC, setpoint 60 degC)\n";
    printRule('-');
    {
        const double sp0 = 20.0, sp1 = 60.0, t_step = 5.0, t_end = 80.0;
        const double sigma = 0.5;

        // Unfiltered derivative (tau = 0).
        PIDController unfiltered(kKp, kKi, kKd, kTs, 0.0, kMinOut, kMaxOut);
        ThermalPlant plant_a(kPlantGain, kPlantTau, kAmbient, kTs);
        RunResult r_unf = simulate(unfiltered, plant_a, sp0, sp1, t_step, t_end, rng, sigma);

        // Filtered derivative (tau = 0.5 s).
        PIDController filtered(kKp, kKi, kKd, kTs, kTau, kMinOut, kMaxOut);
        ThermalPlant plant_b(kPlantGain, kPlantTau, kAmbient, kTs);
        RunResult r_filt = simulate(filtered, plant_b, sp0, sp1, t_step, t_end, rng, sigma);

        Metrics m_unf = analyse(r_unf, sp1, kAmbient, t_step);
        Metrics m_filt = analyse(r_filt, sp1, kAmbient, t_step);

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

        writeCsv("test4_noise.csv", r_filt, {"output_unfiltered"}, {r_unf.output});
    }

    std::cout << '\n';
    printRule();
    std::cout << "  All scenarios complete. CSV files written to the working directory.\n";
    printRule();
    return 0;
}
