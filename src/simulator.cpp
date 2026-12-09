#include "sim/simulator.hpp"

#include <cmath>

namespace sim {

RunResult run(PIDController& pid, ThermalPlant& plant, const Scenario& scenario,
              std::mt19937& rng) {
    RunResult result;
    pid.reset();
    plant.reset();

    std::normal_distribution<double> noise(0.0, scenario.noise_sigma);
    const double ts = pid.config().ts;
    const int steps = static_cast<int>(std::lround(scenario.t_end / ts));

    for (int k = 0; k <= steps; ++k) {
        const double t = k * ts;
        const double sp = (t < scenario.t_step) ? scenario.sp_initial : scenario.sp_final;

        const double y_true = plant.temperature();
        const double y_meas = y_true + (scenario.noise_sigma > 0.0 ? noise(rng) : 0.0);

        const double u = pid.update(sp, y_meas);

        result.t.push_back(t);
        result.setpoint.push_back(sp);
        result.measurement.push_back(y_true);
        result.output.push_back(u);

        plant.step(u);
    }
    return result;
}

} // namespace sim
