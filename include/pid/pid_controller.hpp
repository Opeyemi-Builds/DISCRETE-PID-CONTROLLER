#pragma once

#include "pid/pid_config.hpp"

// Discrete PID for embedded firmware.
//
// Three things on top of the textbook form:
//   - conditional integration, so the integral doesn't charge up while the
//     actuator is pinned at a limit
//   - derivative on the measurement, so a setpoint step doesn't show up in D
//     (that's the "derivative kick")
//   - a one-pole low-pass on D, because differentiating sensor noise is a
//     disaster otherwise
//
// Per sample k, with sample period Ts:
//
//   e        = r - y
//   P        = Kp * e
//   I       += Ki * Ts * e                 (skipped while saturated)
//   dY       = (y[k] - y[k-1]) / Ts
//   D        = alpha * D_prev - (1 - alpha) * Kd * dY
//   u        = clamp(P + I + D, min, max)
//
// with alpha = tau / (tau + Ts). Backward Euler everywhere.
//
// Note the sign on D: we differentiate y, not e, so the term is negated.
//
// Call update() at a fixed rate of 1/Ts. Sample jitter goes straight into the
// I and D terms and there is nothing here that can compensate for it.

class PIDController {
public:
    explicit PIDController(const PidConfig& config);

    // Convenience overload for the common case.
    PIDController(double kp, double ki, double kd, double ts, double tau,
                  double min_output, double max_output);

    // One control step. Returns the output already clamped to the limits.
    double update(double setpoint, double measurement);

    void reset();

    void setConfig(const PidConfig& config);
    void setGains(double kp, double ki, double kd);
    void setSampleTime(double ts);
    void setDerivativeFilterTau(double tau);
    void setOutputLimits(double min_output, double max_output);

    // Feature switches. These exist so the test harness can turn each safeguard
    // off and compare against it; you shouldn't need them in production.
    void setDerivativeOnMeasurement(bool enabled);
    void setAntiWindupEnabled(bool enabled);

    const PidConfig& config() const { return config_; }
    double integral() const { return integral_; }
    double lastOutput() const { return last_output_; }

private:
    void validate() const;

    PidConfig config_;

    double integral_ = 0.0;         // I[k-1]
    double prev_measurement_ = 0.0; // y[k-1]
    double prev_error_ = 0.0;       // e[k-1], only needed in derivative-on-error mode
    double d_filtered_ = 0.0;       // D[k-1]
    double last_output_ = 0.0;

    bool first_update_ = true;
    bool derivative_on_measurement_ = true;
    bool anti_windup_enabled_ = true;
};
