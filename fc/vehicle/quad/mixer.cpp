#include "mixer.h"
#include <algorithm>
#include <cmath>

MixResult mix(const MixerTable& t, double throttle, double roll, double pitch, double yaw, double motor_min) {
    // Step A: how far each motor moves away from the average.
    std::array<double, 4> d;
    double dmax = -1e9, dmin = 1e9;
    for (int i = 0; i < 4; ++i) {
        d[i] = roll * t.roll[i] + pitch * t.pitch[i] + yaw * t.yaw[i];
        dmax = std::max(dmax, d[i]);
        dmin = std::min(dmin, d[i]);
    }

    MixResult r;
    r.limited = false;

    // Step B: if the gap between the strongest and weakest motor is too big to fit, shrink all pushes together.
    const double room = 1.0 - motor_min;
    if (dmax - dmin > room) {
        double s = room / (dmax - dmin);
        for (auto& v : d) v *= s;
        dmax *= s;
        dmin *= s;
        r.limited = true;
    }

    // Step C: slide everything up or down so every motor is inside [motor_min, 1].
    double base = throttle;
    if (base + dmax > 1.0)       { base = 1.0 - dmax;          r.limited = true; }
    if (base + dmin < motor_min) { base = motor_min - dmin;    r.limited = true; }

    for (int i = 0; i < 4; ++i) r.u[i] = base + d[i];
    return r;
}
