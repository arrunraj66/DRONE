#include "attitude.h"
#include <cmath>

Vec3 attitude_error(Quat q_est, Quat q_target) {
    // The turn that takes the estimate onto the target, written in the drone's own axes.
    Quat e = conj(q_est) * q_target;
    // q and -q are the same rotation. Pick the one with w >= 0 so we turn the short way round.
    if (e.w < 0) { e.w = -e.w;  e.x = -e.x;  e.y = -e.y;  e.z = -e.z; }
    double s = std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z);       // sin(angle / 2)
    Vec3 axis_part{e.x, e.y, e.z};
    if (s < 1e-12) return 2.0 * axis_part;                          // practically no turn: avoid dividing by ~0
    double angle = 2.0 * std::atan2(s, e.w);
    return (angle / s) * axis_part;                                 // direction = axis, length = angle
}
