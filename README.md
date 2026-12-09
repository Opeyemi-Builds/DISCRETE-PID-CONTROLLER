# Discrete PID Controller with Anti-Windup & Derivative Filtering

A production-oriented, dependency-free C++17 implementation of a discrete-time PID
controller for embedded firmware, together with a simulation harness that proves
each of its three safeguards against the failure modes of a textbook PID.

**EEE417 — 400-level Electrical & Electronics Engineering project**

---

## Table of Contents

- [The Problem](#the-problem)
- [The Solution](#the-solution)
- [Discrete-Time Mathematics](#discrete-time-mathematics)
- [Project Structure](#project-structure)
- [Build & Run](#build--run)
- [Library Usage](#library-usage)
- [Validation Tests](#validation-tests)
- [Measured Results](#measured-results)
- [Tuning Notes](#tuning-notes)
- [Limitations](#limitations)

---

## The Problem

The PID law taught in control theory is written in continuous time as

```
u(t) = Kp·e(t) + Ki·∫e(t)dt + Kd·de(t)/dt
```

Implemented literally in firmware, it fails in three specific, well-documented ways:

| # | Failure mode | Cause | Consequence on hardware |
|---|---|---|---|
| 1 | **Integral windup** | The integral keeps accumulating while the actuator is clamped at its limit (heater at 100 %, motor stalled) | Large overshoot, long recovery, actuator slammed from limit to limit |
| 2 | **Derivative kick** | The derivative is taken on the error `e = r − y`, so a setpoint step appears as an infinite slope | Violent one-sample output spike on every setpoint change |
| 3 | **Derivative noise amplification** | Differentiation is a high-pass operation; it multiplies sensor noise by `Kd/Ts` | Actuator chatter, audible noise, premature mechanical wear |

A setpoint change of 10 °C with `Kd = 0.5` and `Ts = 0.1 s` produces a raw derivative
of `0.5 × 10 / 0.1 = 50 %` of output for a single sample — enough to saturate a
typical actuator.

## The Solution

Three modifications, each targeting exactly one failure mode:

1. **Conditional integration (dynamic integrator clamping).** The integral is only
   updated when doing so would not push an already-saturated output further into
   saturation. The accumulator is frozen rather than reset, so the loop departs from
   saturation already holding the integral value it had when it entered.
2. **Derivative on measurement.** The derivative is taken on `y`, not `e`. A setpoint
   step then never appears in the derivative term, so the kick is eliminated by
   construction rather than by rate-limiting.
3. **First-order low-pass filter on the derivative term.** A single-pole discrete
   filter with time constant `tau` attenuates the high-frequency content that
   differentiation amplifies, at the cost of a small amount of phase lag.

## Discrete-Time Mathematics

Let `k` be the sample index, `Ts` the sample period, `r[k]` the setpoint and `y[k]` the
measured process variable. All integration and differentiation use the **backward
Euler** rule.

**Error**

```
e[k] = r[k] − y[k]
```

**Proportional term**

```
P[k] = Kp · e[k]
```

**Integral term with conditional integration**

```
I_candidate = I[k−1] + Ki · Ts · e[k]

I[k] = I_candidate   if NOT (saturated AND error pushes further into saturation)
       I[k−1]        otherwise

where saturated = (u_raw > max_output) or (u_raw < min_output)
```

**Filtered derivative on measurement**

```
dY[k]    = (y[k] − y[k−1]) / Ts          (backward difference)
D_raw[k] = −Kd · dY[k]
alpha    = tau / (tau + Ts)              (from backward Euler on the lag)
D[k]     = alpha · D[k−1] + (1 − alpha) · D_raw[k]
```

Setting `tau ≤ 0` bypasses the filter, giving `D[k] = D_raw[k]`.

**Output**

```
u_raw[k] = P[k] + I[k] + D[k]
u[k]     = clamp(u_raw[k], min_output, max_output)
```

## Project Structure

```
.
├── include/
│   ├── pid/
│   │   ├── pid_config.hpp        Tuning and limits
│   │   └── pid_controller.hpp    Controller class and difference equations
│   └── sim/
│       ├── thermal_plant.hpp     First-order plant model
│       ├── simulator.hpp         Closed-loop run loop
│       ├── metrics.hpp           Tracking and chatter metrics
│       └── csv_writer.hpp        Time-series export
├── src/
│   ├── pid_controller.cpp
│   ├── thermal_plant.cpp
│   ├── simulator.cpp
│   ├── metrics.cpp
│   ├── csv_writer.cpp
│   └── main.cpp                  Scenario definitions and presentation
├── tests/
│   └── test_pid_controller.cpp   Unit tests
├── docs/
│   ├── DERIVATION.md             Where every equation comes from
│   ├── TESTING.md                What each scenario isolates
│   └── RESULTS.md                Measured numbers and interpretation
├── .github/workflows/ci.yml
├── CMakeLists.txt
├── Makefile
└── README.md
```

The controller has **no dependency on the simulator**. `include/pid` and
`src/pid_controller.cpp` can be dropped into any firmware project as-is; everything
under `sim/` and `main.cpp` is the test harness.

**Simulated plant.** A first-order thermal system:

```
tau_p · dT/dt = K · u − (T − T_ambient)
```

with `K = 1 °C/%`, `tau_p = 20 s`, `T_ambient = 20 °C`, discretised **exactly**
(zero-order hold), which is unconditionally stable and matches the continuous
response at every sample instant:

```
T[k+1] = T_ss + (T[k] − T_ss) · exp(−Ts / tau_p),    T_ss = T_ambient + K·u
```

## Build & Run

Requires a C++17 compiler. No external libraries.

**With CMake**

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
./build/pid_sim
```

**With the Makefile**

```bash
make          # builds the simulator and the tests
make run      # runs all four scenarios
make test     # runs the unit tests
```

**Directly, with no build system at all**

```bash
g++ -std=c++17 -Iinclude src/main.cpp src/*.cpp -o pid_sim
./pid_sim
```

The simulator accepts `--test N` to run a single scenario (1–4) instead of all four.

The program prints a metrics summary and writes four CSV files to the working
directory:

| File | Contents |
|---|---|
| `test1_baseline.csv` | Baseline step response |
| `test2_derivative_kick.csv` | Our output/measurement + naive PID output/measurement |
| `test3_antiwindup.csv` | Clamped output/measurement + windup output/measurement |
| `test4_noise.csv` | Filtered output/measurement + unfiltered output/measurement |

All CSV columns are `time_s, setpoint, measurement, output` followed by the
comparison trace. Results are reproducible — the noise engine uses a fixed seed.

## Library Usage

```cpp
#include "pid/pid_controller.hpp"

//        Kp   Ki   Kd   Ts    tau   min   max
PIDController pid(2.0, 0.1, 0.5, 0.1, 0.5, 0.0, 100.0);
pid.reset();

// Call once per sample, at a fixed rate of 1/Ts:
double u = pid.update(setpoint, measurement);
actuator_write(u);
```

Or configure it in one piece:

```cpp
PidConfig cfg;
cfg.kp = 2.0;
cfg.ki = 0.1;
cfg.kd = 0.5;
cfg.ts = 0.1;
cfg.tau = 0.5;
cfg.min_output = 0.0;
cfg.max_output = 100.0;

PIDController pid(cfg);
```

**API summary**

| Method | Purpose |
|---|---|
| `update(setpoint, measurement)` | Execute one control step, returns clamped output |
| `reset()` | Clear integrator and derivative history |
| `setConfig(config)` | Replace the whole configuration, re-validated |
| `setGains(kp, ki, kd)` | Retune gains at runtime |
| `setSampleTime(ts)` | Change sample period (must be `> 0`) |
| `setDerivativeFilterTau(tau)` | Change filter time constant; `≤ 0` disables |
| `setOutputLimits(min, max)` | Change actuator limits |
| `setDerivativeOnMeasurement(bool)` | Switch derivative source (for comparison) |
| `setAntiWindupEnabled(bool)` | Enable/disable conditional integration |
| `integral()`, `lastOutput()` | Diagnostics |

Invalid configurations (non-positive `Ts`, `max_output ≤ min_output`) throw
`std::invalid_argument` — configuring limits backwards should fail loudly at startup,
not silently produce a dead controller.

The two feature switches exist so the harness can A/B-test each safeguard with a
single code path, not because they are expected to be toggled in production.

## Validation Tests

Every test changes **one variable** relative to a control run, so each result is
attributable to the feature under test.

### Test 1 — Baseline step response
Setpoint 20 → 60 °C, no noise, all features enabled. Establishes that the loop is
correctly tuned and stable before any comparison is made.

### Test 2 — Derivative kick prevention
Setpoint 20 → 30 °C at `t = 10 s`. Compares derivative-on-error against
derivative-on-measurement **with the filter disabled in both**, so the derivative
source is the only difference. The step is deliberately small enough that neither
controller saturates, so the kick is not clipped by the actuator limit and hidden.

### Test 3 — Anti-windup under saturation
Setpoint 20 → 110 °C. The proportional term alone demands 180 % at the instant of the
step, so the actuator sits at 100 % for ~45 s while the plant catches up. Compares
unconditional integration against conditional integration.

### Test 4 — Sensor noise rejection
Setpoint 20 → 60 °C with additive Gaussian noise (`σ = 0.5 °C`) on the measurement.
Compares an unfiltered derivative (`tau = 0`) against the filtered derivative
(`tau = 0.5 s`). Actuator chatter is quantified as the standard deviation of the
output and the mean absolute sample-to-sample change over the last 20 % of the run
(steady state).

## Measured Results

Tuning used in all tests: `Kp = 2.0`, `Ki = 0.1`, `Kd = 0.5`, `Ts = 0.1 s`,
`tau = 0.5 s`, actuator `[0, 100] %`.

| Test | Metric | Comparison | This controller |
|---|---|---|---|
| 1 | Rise time (10–90 %) | — | 22.0 s |
| 1 | Overshoot | — | 0.03 % |
| 1 | Settling time (±2 %) | — | 43.0 s |
| 1 | Steady-state error | — | 0.01 °C |
| 2 | Peak output after step | 70.1 % (D on error) | **20.1 %** (D on measurement) |
| 2 | Kick reduction | — | **71.3 %** |
| 3 | Overshoot | 9.21 % (no anti-windup) | **0.00 %** |
| 3 | Settling time | 130.5 s (no anti-windup) | **76.4 s** |
| 4 | Output std dev (steady state) | 4.34 % (unfiltered) | **1.34 %** (filtered) |
| 4 | Mean \|Δu\| per sample | 6.05 % (unfiltered) | **1.52 %** (filtered) |
| 4 | Chatter reduction | — | **69.0 %** |

**Reading the results**

- In Test 2 the naive output jumps from 0 % to 70.1 % in a single sample purely
  because of the setpoint step; this controller rises only to the 20.1 % demanded by
  the proportional term, which is the physically correct response.
- In Test 3 unconditional integration charges up during the 45 s of saturation and
  converts it into overshoot and a 54 s longer settling time. Conditional integration
  freezes the accumulator and settles with no overshoot.
- In Test 4 the derivative filter cuts actuator chatter by roughly a factor of three
  at the cost of about 1 s of extra settling time — a good trade for a real
  actuator.

## Tuning Notes

| Parameter | Effect | Guidance |
|---|---|---|
| `Kp` | Speed, stiffness | Raise until overshoot or output noise becomes unacceptable |
| `Ki` | Eliminates steady-state error | Start at `Kp/10`; too high causes oscillation and windup pressure |
| `Kd` | Damping, speed of response | Most sensitive to noise — use with a filter |
| `tau` | Derivative smoothing | Rule of thumb: `5·Ts ≤ tau ≤ 0.2·tau_p` |
| `Ts` | Sample period | `Ts ≤ tau_p/10`; jitter directly corrupts I and D |

Rules of thumb that fall out of the tuning used here:

- The derivative filter adds phase lag. Keep `tau` well below the plant time constant
  (`tau_p = 20 s` here vs `tau = 0.5 s`), or the `Kd` term starts working against
  stability instead of for it.
- With a backward Euler discretisation the integral gain is not normalised by `Ts` in
  a way that guarantees identical closed-loop response across sample rates. If you
  change `Ts`, retune `Ki` (and `Kd`) proportionally, or normalise them by `Ts` in
  your application layer.

## Limitations

The implementation is deliberately scoped for clarity and embedded use. It does not
include:

- **Setpoint weighting / 2-DOF PID.** The proportional term still acts on the full
  error, so a large setpoint step still produces a proportional transient. Only the
  derivative kick is removed. Add weighting (`P = Kp·(b·r − y)`) if you need to
  soften the proportional response too.
- **Bumpless transfer.** Switching from manual to automatic control will step the
  output unless you preload the integrator (`I = u_manual − P − D`).
- **Adaptive sample time.** The controller assumes a uniform `Ts`. For variable-rate
  execution, or anti-aliasing on a noisy sensor, an event-triggered or variable-`Ts`
  variant is required.
- **Actuator rate limiting.** Only absolute limits are enforced; slew-rate limits on
  the output are left to the caller.
