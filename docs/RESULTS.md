# Measured Results

Tuning used in every test: `Kp = 2.0`, `Ki = 0.1`, `Kd = 0.5`, `Ts = 0.1 s`,
`tau = 0.5 s`, actuator range `[0, 100] %`.

## Summary

| Test | Metric | Comparison | This controller |
|---|---|---|---|
| 1 | Rise time (10-90 %) | - | 22.0 s |
| 1 | Overshoot | - | 0.03 % |
| 1 | Settling time (+/-2 %) | - | 43.0 s |
| 1 | Steady-state error | - | 0.01 degC |
| 2 | Peak output after step | 70.1 % (D on error) | **20.1 %** (D on measurement) |
| 2 | Kick reduction | - | **71.3 %** |
| 3 | Overshoot | 9.21 % (no anti-windup) | **0.00 %** |
| 3 | Settling time | 130.5 s (no anti-windup) | **76.4 s** |
| 4 | Output std dev | 4.34 % (unfiltered) | **1.34 %** (filtered) |
| 4 | Mean abs du per sample | 6.05 % (unfiltered) | **1.52 %** (filtered) |
| 4 | Chatter reduction | - | **69.0 %** |

## Interpretation

**Test 1.** The loop tracks the step with negligible overshoot and settles in
43 s, which is consistent with a closed-loop bandwidth of roughly
`Kp/tau_p = 0.1 rad/s`. The steady-state error is 0.01 degC, i.e. the
integrator is doing its job.

**Test 2.** The naive controller jumps from 0 % to 70.1 % in a single sample
purely because the setpoint moved. This controller rises only to the 20.1 %
demanded by the proportional term, which is the physically correct response to
a 10 degC step. The 71 % reduction is the derivative kick removed.

**Test 3.** Unconditional integration charges up during the 45 s of saturation
and converts that stored energy into 9.2 % overshoot and a settling time 54 s
longer than the clamped case. Conditional integration freezes the accumulator
and settles with no overshoot at all.

**Test 4.** The derivative filter cuts actuator chatter by roughly a factor of
three, at the cost of about 1 s of extra settling time. For a real actuator that
is a good trade: chatter is wear, settling time is not.

## Reproducing

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
./build/pid_sim
```

The numbers above come from a fixed noise seed and are stable across runs.
