#include "pid/pid_controller.hpp"

#include <algorithm>
#include <stdexcept>

PIDController::PIDController(const PidConfig& config) : config_(config) {
    validate();
}

PIDController::PIDController(double kp, double ki, double kd, double ts, double tau,
                             double min_output, double max_output)
    : config_{kp, ki, kd, ts, tau, min_output, max_output} {
    validate();
}

void PIDController::validate() const {
    // Failing here is better than a controller that silently never moves.
    if (!(config_.ts > 0.0)) {
        throw std::invalid_argument("PIDController: Ts must be > 0");
    }
    if (!(config_.max_output > config_.min_output)) {
        throw std::invalid_argument("PIDController: max_output must be > min_output");
    }
}

double PIDController::update(double setpoint, double measurement) {
    const double error = setpoint - measurement;

    // P
    const double p_term = config_.kp * error;

    const double output = p_term;

    prev_measurement_ = measurement;
    prev_error_ = error;
    last_output_ = output;
    return output;
}
