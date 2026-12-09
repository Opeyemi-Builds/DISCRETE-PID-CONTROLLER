#ifndef PID_CONTROLLER_HPP
#define PID_CONTROLLER_HPP

/**
 * @file PIDController.hpp
 * @brief Discrete-time PID controller for embedded firmware.
 *
 * Implements the three features that separate a textbook PID from one that
 * survives contact with real hardware:
 *
 *   1. Conditional-integration anti-windup (dynamic integrator clamping)
 *   2. Derivative on measurement (no derivative kick on setpoint changes)
 *   3. First-order low-pass filter on the derivative term (noise rejection)
 *
 * ---------------------------------------------------------------------------
 * DISCRETE DIFFERENCE EQUATIONS
 * ---------------------------------------------------------------------------
 * Let k be the sample index, Ts the sample period, r[k] the setpoint and
 * y[k] the measured process variable.
 *
 *   Error
 *       e[k] = r[k] - y[k]
 *
 *   Proportional term
 *       P[k] = Kp * e[k]
 *
 *   Integral term (backward Euler)
 *       I[k] = I[k-1] + Ki * Ts * e[k]
 *
 *       Anti-windup: the update above is *skipped* (the accumulator is frozen)
 *       when the controller output is saturated AND the current error would
 *       push it further into saturation:
 *
 *           freeze if (u_raw > max_output && e[k] > 0)
 *                  or (u_raw < min_output && e[k] < 0)
 *
 *       This is "conditional integration". It stops the integrator from
 *       charging up while the actuator is pinned at its limit, which is the
 *       root cause of the huge overshoot seen in naive firmware.
 *
 *   Derivative term (on measurement, backward difference)
 *       dY[k]    = (y[k] - y[k-1]) / Ts
 *       D_raw[k] = -Kd * dY[k]
 *
 *       Differentiating the measurement instead of the error means a step
 *       change in r[k] does not appear in the derivative at all, so there is
 *       no "derivative kick".
 *
 *   Derivative low-pass filter (backward Euler on a first-order lag)
 *       alpha    = tau / (tau + Ts)
 *       D[k]     = alpha * D[k-1] + (1 - alpha) * D_raw[k]
 *
 *       tau is the filter time constant in seconds. tau = 0 disables the
 *       filter (D[k] = D_raw[k]). Larger tau = smoother but more phase lag.
 *
 *   Output
 *       u_raw[k] = P[k] + I[k] + D[k]
 *       u[k]     = clamp(u_raw[k], min_output, max_output)
 *
 * ---------------------------------------------------------------------------
 * USAGE
 * ---------------------------------------------------------------------------
 *   PIDController pid(2.0, 0.1, 0.5, 0.1, 0.5, 0.0, 100.0);
 *   pid.reset();
 *   for (;;) {
 *       double u = pid.update(setpoint, measurement);
 *       actuator_write(u);
 *   }
 *
 * Call update() at a fixed rate of exactly 1/Ts. The controller assumes a
 * uniform sample period; jitter directly corrupts the integral and derivative
 * terms.
 */

class PIDController {
public:
    /**
     * @param kp          Proportional gain.
     * @param ki          Integral gain (units of output per unit error-second).
     * @param kd          Derivative gain (units of output per unit error/second).
     * @param ts          Sample period in seconds. Must be > 0.
     * @param tau         Derivative filter time constant in seconds.
     *                    tau <= 0 disables the filter.
     * @param min_output  Lower actuator limit.
     * @param max_output  Upper actuator limit. Must be > min_output.
     */
    PIDController(double kp, double ki, double kd, double ts, double tau,
                  double min_output, double max_output);

    /**
     * @brief Execute one control step.
     * @param setpoint     Desired process value r[k].
     * @param measurement  Measured process value y[k].
     * @return Controller output u[k], already clamped to the actuator limits.
     */
    double update(double setpoint, double measurement);

    /** @brief Clear all internal state (integrator, derivative history). */
    void reset();

    // ---- Tuning -----------------------------------------------------------
    void setGains(double kp, double ki, double kd);
    void setSampleTime(double ts);
    void setDerivativeFilterTau(double tau);
    void setOutputLimits(double min_output, double max_output);

    // ---- Feature switches (used by the validation harness) -----------------
    /** @brief true = derivative on measurement (default), false = on error. */
    void setDerivativeOnMeasurement(bool enabled);
    /** @brief true = conditional-integration anti-windup (default). */
    void setAntiWindupEnabled(bool enabled);

    // ---- Accessors --------------------------------------------------------
    double kp() const { return kp_; }
    double ki() const { return ki_; }
    double kd() const { return kd_; }
    double ts() const { return ts_; }
    double tau() const { return tau_; }
    double minOutput() const { return min_output_; }
    double maxOutput() const { return max_output_; }
    double integral() const { return integral_; }
    double lastOutput() const { return last_output_; }

private:
    double kp_;
    double ki_;
    double kd_;
    double ts_;
    double tau_;
    double min_output_;
    double max_output_;

    double integral_;          ///< I[k-1] accumulator.
    double prev_measurement_;  ///< y[k-1].
    double prev_error_;        ///< e[k-1], only used in derivative-on-error mode.
    double d_filtered_;        ///< D[k-1] filtered derivative state.
    double last_output_;       ///< u[k-1], for diagnostics.

    bool first_update_;              ///< True until the first update() call.
    bool derivative_on_measurement_; ///< Derivative source selector.
    bool anti_windup_enabled_;       ///< Conditional-integration selector.
};

#endif // PID_CONTROLLER_HPP
