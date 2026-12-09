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

    // D. Nothing to differentiate on the first call, so it starts at zero.
    double d_term = 0.0;
    if (first_update_) {
        prev_measurement_ = measurement;
        prev_error_ = error;
        first_update_ = false;
    } else {
        // Derivative of y (negated) rather than of e. This is the whole reason
        // a setpoint step doesn't produce a spike in the output.
        const double d_raw = derivative_on_measurement_
                                 ? -config_.kd * (measurement - prev_measurement_) / config_.ts
                                 : config_.kd * (error - prev_error_) / config_.ts;
        d_term = d_raw;
    }

    const double output = p_term + d_term;

    prev_measurement_ = measurement;
    prev_error_ = error;
    last_output_ = output;
    return output;
}
