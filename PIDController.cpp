#include "PIDController.hpp"

#include <algorithm>
#include <stdexcept>

PIDController::PIDController(double kp, double ki, double kd, double ts, double tau,
                             double min_output, double max_output)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      ts_(ts),
      tau_(tau),
      min_output_(min_output),
      max_output_(max_output),
      integral_(0.0),
      prev_measurement_(0.0),
      prev_error_(0.0),
      d_filtered_(0.0),
      last_output_(0.0),
      first_update_(true),
      derivative_on_measurement_(true),
      anti_windup_enabled_(true) {
    if (!(ts_ > 0.0)) {
        throw std::invalid_argument("PIDController: sample time Ts must be > 0");
    }
    if (!(max_output_ > min_output_)) {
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

    // -----------------------------------------------------------------------
    // 1. Proportional term: P[k] = Kp * e[k]
    // -----------------------------------------------------------------------
    const double p_term = kp_ * error;

    // -----------------------------------------------------------------------
    // 2. Derivative term: derivative on measurement, then low-pass filtered.
    //    On the very first call there is no y[k-1], so the derivative is 0.
    // -----------------------------------------------------------------------
    double d_term = 0.0;
    if (first_update_) {
        prev_measurement_ = measurement;
        prev_error_ = error;
        d_filtered_ = 0.0;
        first_update_ = false;
    } else {
        // Raw derivative. Differentiating the measurement (and negating it)
        // means a setpoint step never enters this term -> no derivative kick.
        const double d_raw = derivative_on_measurement_
                                 ? -kd_ * (measurement - prev_measurement_) / ts_
                                 : kd_ * (error - prev_error_) / ts_;

        // First-order low-pass: D[k] = alpha*D[k-1] + (1-alpha)*D_raw[k]
        // with alpha = tau / (tau + Ts). tau <= 0 bypasses the filter.
        if (tau_ > 0.0) {
            const double alpha = tau_ / (tau_ + ts_);
            d_filtered_ = alpha * d_filtered_ + (1.0 - alpha) * d_raw;
        } else {
            d_filtered_ = d_raw;
        }
        d_term = d_filtered_;
    }

    // -----------------------------------------------------------------------
    // 3. Integral term with conditional-integration anti-windup.
    //    Compute the candidate accumulator, test whether the resulting output
    //    would saturate, and only commit the update if it would not push the
    //    actuator further into its limit.
    // -----------------------------------------------------------------------
    const double integral_candidate = integral_ + ki_ * ts_ * error;
    const double u_raw_candidate = p_term + integral_candidate + d_term;

    const bool saturating_high = u_raw_candidate > max_output_;
    const bool saturating_low = u_raw_candidate < min_output_;
    const bool error_pushes_high = error > 0.0;
    const bool error_pushes_low = error < 0.0;

    const bool freeze_integral =
        anti_windup_enabled_ &&
        ((saturating_high && error_pushes_high) || (saturating_low && error_pushes_low));

    if (!freeze_integral) {
        integral_ = integral_candidate;
    }

    // -----------------------------------------------------------------------
    // 4. Output: sum the terms and clamp to the actuator limits.
    // -----------------------------------------------------------------------
    const double u_raw = p_term + integral_ + d_term;
    const double output = std::clamp(u_raw, min_output_, max_output_);

    // -----------------------------------------------------------------------
    // 5. Store history for the next sample.
    // -----------------------------------------------------------------------
    prev_measurement_ = measurement;
    prev_error_ = error;
    last_output_ = output;

    return output;
}

void PIDController::setGains(double kp, double ki, double kd) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void PIDController::setSampleTime(double ts) {
    if (!(ts > 0.0)) {
        throw std::invalid_argument("PIDController: sample time Ts must be > 0");
    }
    ts_ = ts;
}

void PIDController::setDerivativeFilterTau(double tau) {
    tau_ = tau;
}

void PIDController::setOutputLimits(double min_output, double max_output) {
    if (!(max_output > min_output)) {
        throw std::invalid_argument("PIDController: max_output must be > min_output");
    }
    min_output_ = min_output;
    max_output_ = max_output;
}

void PIDController::setDerivativeOnMeasurement(bool enabled) {
    derivative_on_measurement_ = enabled;
}

void PIDController::setAntiWindupEnabled(bool enabled) {
    anti_windup_enabled_ = enabled;
}
