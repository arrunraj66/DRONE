// imu_mount.h: how the IMU chip sits on the drone, and what calibration found.
// The chip measures in ITS OWN axes. This turns raw chip readings into the drone's body axes (x forward, y right, z down),
// which is what the flight code expects. The same code runs in the simulator, in HITL and on the real board's driver.
#pragma once
#include <cmath>
#include "quat.h"

struct ImuMount {
    Quat q_body_from_sensor{1, 0, 0, 0};   // turns a vector written in chip axes into body axes (no turn = identity)
    Vec3 gyro_offset{0, 0, 0};             // constant gyro error found by calibration, rad/s, in chip axes
    Vec3 accel_offset{0, 0, 0};            // same for the accelerometer, m/s^2

    // raw chip reading -> body axes: first remove the calibration offset (still in chip axes), then turn
    Vec3 gyro_to_body(Vec3 raw)  const { return rotate(q_body_from_sensor, raw - gyro_offset); }
    Vec3 accel_to_body(Vec3 raw) const { return rotate(q_body_from_sensor, raw - accel_offset); }
    // the opposite turn: a true body-axes vector as the chip would see it (used by the simulator only)
    Vec3 to_sensor(Vec3 body) const { return rotate(conj(q_body_from_sensor), body); }
};
