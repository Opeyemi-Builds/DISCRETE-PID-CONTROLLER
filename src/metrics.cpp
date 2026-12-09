#include "sim/metrics.hpp"

#include <algorithm>
#include <cmath>

namespace sim {

Metrics analyse(const RunResult& result, double sp_final, double y_initial, double t_step) {
    Metrics m;
    const double step = sp_final - y_initial;
    const double band = 0.02 * std::fabs(step);

    double y_max = -1e300;
    double t_rise10 = -1.0;
    double t_rise90 = -1.0;

    for (std::size_t k = 0; k < result.t.size(); ++k) {
        if (result.t[k] < t_step) continue;

        y_max = std::max(y_max, result.measurement[k]);

        const double frac = (result.measurement[k] - y_initial) / step;
        if (t_rise10 < 0.0 && frac >= 0.10) t_rise10 = result.t[k];
        if (t_rise90 < 0.0 && frac >= 0.90) t_rise90 = result.t[k];

        if (std::fabs(result.measurement[k] - sp_final) > band) m.settling_time = result.t[k];
    }

    m.overshoot_pct = (step > 0.0) ? std::max(0.0, (y_max - sp_final) / step * 100.0) : 0.0;
    m.rise_time = (t_rise10 >= 0.0 && t_rise90 >= 0.0) ? (t_rise90 - t_rise10) : -1.0;
    m.steady_state_error = std::fabs(result.measurement.back() - sp_final);

    for (double u : result.output) m.peak_output = std::max(m.peak_output, std::fabs(u));

    // Chatter is measured in steady state only: std dev of u and the mean
    // sample-to-sample step, over the last 20% of the run.
    const std::size_t start = static_cast<std::size_t>(0.8 * result.output.size());
    double sum = 0.0;
    double sum_sq = 0.0;
    double sum_du = 0.0;
    std::size_t n = 0;
    for (std::size_t k = start; k < result.output.size(); ++k) {
        sum += result.output[k];
        sum_sq += result.output[k] * result.output[k];
        if (k > start) sum_du += std::fabs(result.output[k] - result.output[k - 1]);
        ++n;
    }
    if (n > 0) {
        const double mean = sum / static_cast<double>(n);
        m.output_std = std::sqrt(std::max(0.0, sum_sq / static_cast<double>(n) - mean * mean));
        m.mean_abs_du = (n > 1) ? sum_du / static_cast<double>(n - 1) : 0.0;
    }

    return m;
}

} // namespace sim
