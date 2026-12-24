#include "est.h"
#include <algorithm>
#include <cmath>

namespace {
constexpr double G = 9.80665;

// Small rotation from a "rotation vector": direction = axis, length = angle in radians.
Quat from_rotvec(Vec3 r) {
    double th = norm(r);
    if (th < 1e-9) return {1, r.x / 2, r.y / 2, r.z / 2};
    double s = std::sin(th / 2) / th;
    return {std::cos(th / 2), r.x * s, r.y * s, r.z * s};
}
}  // namespace

void AttitudeEstimator::update(const ImuSample& imu, bool resting) {
    if (!imu.valid) return;

    if (!started_) {                                  // first sample: take roll and pitch straight from the accelerometer
        double n = norm(imu.accel);
        Vec3 m = n > 1e-6 ? imu.accel * (1.0 / n) : Vec3{0, 0, -1};     // direction of "up", seen from the drone
        double pitch = std::asin(std::max(-1.0, std::min(1.0, m.x)));
        double roll  = std::atan2(-m.y, -m.z);
        q_ = from_euler(roll, pitch, 0.0);            // yaw cannot be known from gravity: start at 0
        last_us_ = imu.t_us;
        started_ = true;
        return;
    }
    if (imu.t_us <= last_us_) return;                 // same or older sample: ignore
    double dt = (double)(imu.t_us - last_us_) * 1e-6;
    last_us_ = imu.t_us;

    // 1) where the estimate thinks "up" is, in the drone's own frame
    Vec3 v = rotate_inverse(q_, Vec3{0, 0, -1});

    // 2) where the accelerometer says "up" is, but only if it feels about 1 g (otherwise the drone is accelerating: don't trust it)
    Vec3 e{0, 0, 0};
    double n = norm(imu.accel);
    if (std::fabs(n - G) < p_.accel_gate * G) {
        Vec3 m = imu.accel * (1.0 / n);
        e = cross(m, v);                               // the twist that would swing the estimate toward the measurement
    }

    // 3) learn the gyro offset, then correct the gyro and nudge it toward the accelerometer
    const double kp = resting ? std::max(p_.tilt_gain, p_.ground_tilt_gain) : p_.tilt_gain;
    const double ki = resting ? std::max(p_.bias_gain, p_.ground_bias_gain) : p_.bias_gain;
    bias_ = bias_ - ki * dt * e;
    Vec3 w = imu.gyro - bias_ + kp * e;

    // 4) turn by (w * dt), keeping the rotation a pure rotation
    q_ = normalized(q_ * from_rotvec(w * dt));
}

void AttitudeEstimator::rotate_world(Vec3 rv, double learn) {
    if (!started_) return;
    q_ = normalized(from_rotvec(rv) * q_);                     // a turn about world axes goes on the LEFT
    bias_ = bias_ - learn * rotate_inverse(q_, rv);            // a gyro that keeps needing the same turn has an offset
}
