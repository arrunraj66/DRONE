// step_metrics.h: how good was a step response? (piece 55) You ask for 10 degrees and watch what the drone does. Three numbers say it:
//   rise time    - how long from 10 % to 90 % of the way there (small = quick)
//   overshoot    - how far it went past the target, as a percentage of the step (0 = it crept up without passing)
//   settle time  - after this long it stays within 5 % of the target for good
// Plain numbers in, plain numbers out: no drone, no screen.
#pragma once
#include <cmath>
#include <vector>

struct StepMetrics {
    bool   ok = false;            // false: too little data, or a target of zero
    double rise_s = -1;           // -1: never got to 90 %
    double overshoot_pct = 0;
    double settle_s = -1;         // -1: still outside the 5 % band at the end of the data
    double final_err = 0;         // target minus the average of the last tenth of the data (the steady-state error)
};

// t[i] seconds since the step was asked for (rising, first sample at or after 0), y[i] what was measured, target = the asked-for value.
inline StepMetrics step_metrics(const std::vector<double>& t, const std::vector<double>& y, double target) {
    StepMetrics m;
    const size_t n = t.size();
    if (n < 10 || y.size() != n || std::fabs(target) < 1e-9) return m;
    const double s = target > 0 ? 1.0 : -1.0, T = std::fabs(target);       // work with a positive step, whichever way it went
    double t10 = -1, t90 = -1, peak = -1e300;
    for (size_t i = 0; i < n; ++i) {
        const double v = s * y[i] / T;                                     // 1.0 = at the target
        peak = std::fmax(peak, v);
        if (t10 < 0 && v >= 0.1) t10 = t[i];
        if (t90 < 0 && v >= 0.9) t90 = t[i];
    }
    if (t10 >= 0 && t90 >= 0) m.rise_s = t90 - t10;
    m.overshoot_pct = std::fmax(0.0, (peak - 1.0) * 100.0);
    double last_out = -1;                                                  // the last moment it was outside the 5 % band
    for (size_t i = 0; i < n; ++i) if (std::fabs(s * y[i] / T - 1.0) > 0.05) last_out = t[i];
    if (last_out < t[n - 1]) m.settle_s = last_out < 0 ? 0.0 : last_out;
    const size_t k = n - std::max<size_t>(1, n / 10);
    double sum = 0;
    for (size_t i = k; i < n; ++i) sum += y[i];
    m.final_err = target - sum / (double)(n - k);
    m.ok = true;
    return m;
}
