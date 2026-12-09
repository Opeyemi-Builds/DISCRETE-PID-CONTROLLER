#pragma once

#include "sim/simulator.hpp"

namespace sim {

struct Metrics {
    double overshoot_pct = 0.0;
    double rise_time = -1.0;     // 10% -> 90%, -1 if never reached
    double settling_time = 0.0;  // last exit from the +/-2% band
    double steady_state_error = 0.0;
    double peak_output = 0.0;
    double output_std = 0.0;     // steady-state actuator chatter
    double mean_abs_du = 0.0;
};

Metrics analyse(const RunResult& result, double sp_final, double y_initial, double t_step);

} // namespace sim
