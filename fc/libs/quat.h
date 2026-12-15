// Quat: a rotation stored as four numbers (w, x, y, z), w first.
// Convention: q rotates a vector from BODY frame to WORLD frame.
#pragma once
#include "vec3.h"

struct Quat {
    double w = 1, x = 0, y = 0, z = 0;   // default = "no rotation"
};

inline Quat operator*(Quat a, Quat b) {            // do rotation b first, then a
    return {a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
            a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
            a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
            a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w};
}
inline Quat conj(Quat q) { return {q.w, -q.x, -q.y, -q.z}; }   // the opposite rotation
inline Quat normalized(Quat q) {
    double n = std::sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    return {q.w/n, q.x/n, q.y/n, q.z/n};
}

// body -> world:  v_world = q * v_body * conj(q), written out without the extra quaternion.
inline Vec3 rotate(Quat q, Vec3 v) {
    Vec3 u{q.x, q.y, q.z};
    Vec3 t = 2.0 * cross(u, v);
    return v + q.w * t + cross(u, t);
}
inline Vec3 rotate_inverse(Quat q, Vec3 v) { return rotate(conj(q), v); }   // world -> body

// Angle conventions: roll about x (right side down = +), pitch about y (nose up = +), yaw about z (nose right = +).
inline Quat from_euler(double roll, double pitch, double yaw) {
    double cr = std::cos(roll/2),  sr = std::sin(roll/2);
    double cp = std::cos(pitch/2), sp = std::sin(pitch/2);
    double cy = std::cos(yaw/2),   sy = std::sin(yaw/2);
    return {cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy};
}
struct Euler { double roll, pitch, yaw; };
inline Euler to_euler(Quat q) {
    return {std::atan2(2*(q.w*q.x + q.y*q.z), 1 - 2*(q.x*q.x + q.y*q.y)),
            std::asin (2*(q.w*q.y - q.z*q.x)),
            std::atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))};
}
