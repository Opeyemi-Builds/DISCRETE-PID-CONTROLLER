# Derivation of the Discrete PID Equations

This note derives every equation the controller implements, starting from the
continuous PID law and ending at the difference equations in
`include/pid/pid_controller.hpp`.

## 1. The continuous controller

The parallel form of the PID law is

```
u(t) = Kp e(t) + Ki * integral(e) + Kd de/dt
```

with `e(t) = r(t) - y(t)`. Three operations have to be discretised: a gain, an
integral and a derivative.

## 2. Backward Euler

Backward Euler approximates a derivative at sample `k` using the current and
previous values:

```
dx/dt ~= (x[k] - x[k-1]) / Ts
```

and an integral by a left-endpoint rectangle rule:

```
integral(e) ~= Ts * sum(e[j])
```

Backward Euler is chosen over forward Euler because it is unconditionally
stable for the first-order systems this controller is used with, and because
the derivative estimate uses the newest measurement rather than the oldest.

## 3. Proportional term

```
P[k] = Kp * e[k]
```

No discretisation error: a gain is a gain.

## 4. Integral term

Applying the rectangle rule incrementally:

```
I[k] = I[k-1] + Ki * Ts * e[k]
```

The accumulator `I` is the only state the integral term needs.

## 5. Derivative term

### 5.1 Why differentiate the measurement

Differentiating the error gives

```
de/dt = dr/dt - dy/dt
```

A step change in the setpoint makes `dr/dt` a Dirac impulse, so the derivative
term produces a one-sample spike of magnitude `Kd * dr / Ts`. This is the
derivative kick.

Differentiating the measurement instead removes the setpoint from the term
entirely:

```
D[k] = -Kd * (y[k] - y[k-1]) / Ts
```

The sign is negative because the derivative of the error is `-dy/dt` when the
setpoint is constant. A setpoint step now produces no derivative response at
all, by construction rather than by filtering.

### 5.2 The low-pass filter

Differentiation amplifies high-frequency content, including sensor noise. A
first-order lag is applied to the derivative:

```
tau * dD/dt + D = D_raw
```

Discretising with backward Euler:

```
tau * (D[k] - D[k-1]) / Ts + D[k] = D_raw[k]
```

Solving for `D[k]`:

```
D[k] * (tau/Ts + 1) = D_raw[k] + (tau/Ts) * D[k-1]
D[k] = alpha * D[k-1] + (1 - alpha) * D_raw[k],    alpha = tau / (tau + Ts)
```

`alpha` lies in `[0, 1)` for `tau >= 0`. As `tau -> 0`, `alpha -> 0` and the
filter disappears; as `tau -> infinity`, `alpha -> 1` and the derivative is
frozen. The filter adds phase lag, so `tau` must stay well below the plant time
constant.

## 6. Anti-windup

Without protection, the integral accumulates whenever the error is non-zero,
including while the actuator is saturated. The accumulator can reach a value
far larger than the steady-state demand, and the loop then has to unwind it
before the output can come back off the limit. The result is overshoot and a
long recovery.

Conditional integration freezes the accumulator while the output is saturated
and the error is still pushing in the same direction:

```
I_candidate = I[k-1] + Ki * Ts * e[k]
u_candidate = P[k] + I_candidate + D[k]

freeze = (u_candidate > max_output and e[k] > 0)
      or (u_candidate < min_output and e[k] < 0)

I[k] = I[k-1]        if freeze
       I_candidate   otherwise
```

Freezing rather than resetting matters: when the output leaves saturation the
loop resumes with the integral it had on entry, so there is no discontinuity in
the control effort.

## 7. Output

```
u_raw[k] = P[k] + I[k] + D[k]
u[k]     = clamp(u_raw[k], min_output, max_output)
```

The clamp is the physical actuator limit. The anti-windup test above uses the
unclamped candidate so that saturation is detected before the clamp hides it.

## 8. Stability notes

- The closed-loop sample rate should satisfy `Ts <= tau_p / 10`, where `tau_p`
  is the dominant plant time constant. Here `Ts = 0.1 s` against `tau_p = 20 s`.
- The derivative filter contributes a pole at `z = alpha`. Keeping `tau` small
  keeps that pole near the origin, where it adds little phase lag.
- `Ki` and `Kd` are not normalised by `Ts` in this implementation. Changing the
  sample rate requires retuning both, or normalising them in the application
  layer.
