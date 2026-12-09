# Testing Methodology

The harness is built around one rule: each test changes exactly one variable
relative to a control run, so any difference in the results is attributable to
the feature under test.

## Plant

A first-order thermal system stands in for the actuator:

```
tau_p * dT/dt = K * u - (T - T_ambient)
```

with `K = 1 degC/%`, `tau_p = 20 s`, `T_ambient = 20 degC`. It is discretised
exactly (zero-order hold) rather than with a numerical integrator, so the plant
itself contributes no error to the comparison:

```
T[k+1] = T_ss + (T[k] - T_ss) * exp(-Ts/tau_p),    T_ss = T_ambient + K*u
```

## Metrics

| Metric | Definition |
|---|---|
| Overshoot | `(y_max - r) / (r - y_0) * 100 %`, measured after the step |
| Rise time | Time from 10 % to 90 % of the step |
| Settling time | Last time the response leaves the +/-2 % band |
| Steady-state error | `abs(y_end - r)` |
| Peak output | `max abs(u)` over the run |
| Output std dev | Standard deviation of `u` over the last 20 % of the run |
| Mean abs du | Mean sample-to-sample change in `u` over the last 20 % of the run |

The last two quantify actuator chatter, which is what a noisy derivative term
actually causes on hardware.

## Test 1 - Baseline

Setpoint 20 -> 60 degC, no noise, all safeguards enabled. This is a sanity
check: if the loop does not track cleanly here, nothing downstream is
meaningful.

## Test 2 - Derivative kick

Setpoint 20 -> 30 degC at `t = 10 s`. Two controllers are run:

- derivative on error (textbook form)
- derivative on measurement (this implementation)

The derivative filter is disabled in both so the derivative source is the only
difference. The step is deliberately small enough that neither controller
saturates; otherwise the actuator limit would clip the kick and hide it.

## Test 3 - Anti-windup

Setpoint 20 -> 110 degC. The proportional term alone demands 180 % at the
instant of the step, so the actuator sits at 100 % for roughly 45 s while the
plant catches up. Two controllers are run:

- unconditional integration
- conditional integration

The setpoint is reachable (steady-state demand is 90 %), so the only reason the
unclamped controller misbehaves is the integral it accumulated while saturated.

## Test 4 - Sensor noise

Setpoint 20 -> 60 degC with additive Gaussian noise (`sigma = 0.5 degC`) on the
measurement. Two controllers are run:

- unfiltered derivative (`tau = 0`)
- filtered derivative (`tau = 0.5 s`)

Chatter is measured in steady state only, so the transient does not contaminate
the comparison.

## Reproducibility

The noise engine is seeded with a fixed constant, so repeated runs produce
identical numbers. Every scenario writes its full time series to a CSV file for
inspection in a spreadsheet.
