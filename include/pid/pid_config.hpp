#pragma once

// Tuning and limits in one struct, so a configuration can be loaded, validated
// and applied as a unit instead of through six separate setters.
struct PidConfig {
    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
    double ts = 0.1;          // sample period, seconds
    double tau = 0.0;         // derivative filter time constant, seconds; <= 0 disables
    double min_output = 0.0;
    double max_output = 100.0;
};
