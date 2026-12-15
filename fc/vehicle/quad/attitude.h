// attitude.h: how far, and which way, the drone has to turn to get from the attitude it has to the attitude it wants.
#pragma once
#include "quat.h"

// q_est and q_target both turn a vector from the drone's body to the world (same convention as everywhere).
// Returns the turn as a "rotation vector" in the drone's OWN axes (x forward, y right, z down), in radians:
// the direction is the axis to turn about, the length is the angle. Always the short way round (at most 180 degrees).
// Positive x = roll right side down, positive y = nose up, positive z = nose right.
Vec3 attitude_error(Quat q_est, Quat q_target);
