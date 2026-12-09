#pragma once

#include "pid/pid_controller.hpp"
#include "sim/thermal_plant.hpp"

#include <random>
#include <vector>

namespace sim {

struct RunResult {
    std::vector<double> t;
    std::vector<double> setpoint;
    std::vector<double> measurement; // noise-free plant output
    std::vector<double> output;      // controller output
};

struct Scenario {
    double sp_initial = 0.0;
    double sp_final = 0.0;
    double t_step = 0.0;
    double t_end = 0.0;
    double noise_sigma = 0.0; // standard deviation of additive Gaussian noise
};

// Closed loop over [0, t_end] with a step in the setpoint at t_step.
// The controller sees measurement + noise, the metrics see the clean signal.
RunResult run(PIDController& pid, ThermalPlant& plant, const Scenario& scenario,
              std::mt19937& rng);

} // namespace sim
