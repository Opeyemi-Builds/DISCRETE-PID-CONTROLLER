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

void PIDController::reset() {
    integral_ = 0.0;
    prev_measurement_ = 0.0;
    prev_error_ = 0.0;
    d_filtered_ = 0.0;
    last_output_ = 0.0;
    first_update_ = true;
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
        // One-pole low-pass, backward Euler: D = alpha*D_prev + (1-alpha)*raw
        if (config_.tau > 0.0) {
            const double alpha = config_.tau / (config_.tau + config_.ts);
            d_filtered_ = alpha * d_filtered_ + (1.0 - alpha) * d_raw;
        } else {
            d_filtered_ = d_raw;
        }
        d_term = d_filtered_;
    }

    // I, but only if it's going somewhere useful.
    //
    // Work out what the output would be with the new integral. If that's past a
    // limit and the error is still pushing in the same direction, leave the
    // accumulator alone. Once the error changes sign or the output comes back
    // off the limit, integration resumes from where it stopped.
    const double integral_candidate = integral_ + config_.ki * config_.ts * error;
    const double u_candidate = p_term + integral_candidate + d_term;

    const bool pushing_high = u_candidate > config_.max_output && error > 0.0;
    const bool pushing_low = u_candidate < config_.min_output && error < 0.0;

    if (!(anti_windup_enabled_ && (pushing_high || pushing_low))) {
        integral_ = integral_candidate;
    }

    const double output = std::clamp(p_term + integral_ + d_term, config_.min_output, config_.max_output);

    prev_measurement_ = measurement;
    prev_error_ = error;
    last_output_ = output;
    return output;
}

void PIDController::setConfig(const PidConfig& config) {
    config_ = config;
    validate();
}

void PIDController::setGains(double kp, double ki, double kd) {
    config_.kp = kp;
    config_.ki = ki;
    config_.kd = kd;
}

void PIDController::setSampleTime(double ts) {
    config_.ts = ts;
    validate();
}

void PIDController::setDerivativeFilterTau(double tau) {
    config_.tau = tau;
}

void PIDController::setOutputLimits(double min_output, double max_output) {
    config_.min_output = min_output;
    config_.max_output = max_output;
    validate();
}

void PIDController::setDerivativeOnMeasurement(bool enabled) {
    derivative_on_measurement_ = enabled;
}

void PIDController::setAntiWindupEnabled(bool enabled) {
    anti_windup_enabled_ = enabled;
}
