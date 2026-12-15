// mag_mount.h: how the compass chip sits on the drone, and what compass calibration found.
// Same idea as ImuMount: raw chip reading -> body axes (x forward, y right, z down). Used by the flight side, HITL and the real driver.
#pragma once
#include <cmath>
#include "quat.h"

struct MagMount {
    Quat q_body_from_sensor{1, 0, 0, 0};   // turns chip axes into body axes (no turn = identity)
    Vec3 offset{0, 0, 0};                  // constant error found by calibration, microtesla, in chip axes

    Vec3 to_body(Vec3 raw) const { return rotate(q_body_from_sensor, raw - offset); }   // remove the offset first, then turn
    Vec3 to_sensor(Vec3 body) const { return rotate(conj(q_body_from_sensor), body); }  // the opposite turn (simulator only)
};
