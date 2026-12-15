// mount_cfg.h: read the IMU and compass mounting from config/vehicle.cfg (piece 45).
// Setup code for the computer (simulator, tests, tools). The flight code and the board never include this:
// reading a text file is not something the flight controller does. On the board the mounting is a few constants.
#pragma once
#include <cmath>
#include <stdexcept>
#include "cfg.h"
#include "imu_mount.h"
#include "mag_mount.h"

inline ImuMount imu_mount_from_cfg(const Cfg& c) {
    const double D2R = 3.14159265358979 / 180.0;
    const double r = c.num("imu.mount_roll_deg"), p = c.num("imu.mount_pitch_deg"), y = c.num("imu.mount_yaw_deg");
    for (double a : {r, p, y})
        if (!std::isfinite(a) || std::fabs(a) > 360) throw std::runtime_error("imu.mount_*_deg must be between -360 and 360");
    ImuMount m;
    m.q_body_from_sensor = from_euler(r * D2R, p * D2R, y * D2R);
    m.gyro_offset  = {c.num("imu.gyro_offset_x_rads"), c.num("imu.gyro_offset_y_rads"), c.num("imu.gyro_offset_z_rads")};
    m.accel_offset = {c.num("imu.accel_offset_x_ms2"), c.num("imu.accel_offset_y_ms2"), c.num("imu.accel_offset_z_ms2")};
    return m;
}

inline MagMount mag_mount_from_cfg(const Cfg& c) {
    const double D2R = 3.14159265358979 / 180.0;
    const double r = c.num("mag.mount_roll_deg"), p = c.num("mag.mount_pitch_deg"), y = c.num("mag.mount_yaw_deg");
    for (double a : {r, p, y})
        if (!std::isfinite(a) || std::fabs(a) > 360) throw std::runtime_error("mag.mount_*_deg must be between -360 and 360");
    MagMount m;
    m.q_body_from_sensor = from_euler(r * D2R, p * D2R, y * D2R);
    m.offset = {c.num("mag.offset_x_ut"), c.num("mag.offset_y_ut"), c.num("mag.offset_z_ut")};
    return m;
}
