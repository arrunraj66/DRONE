// hal.h: the ONLY door between flight code and the outside world (sensors, motors, clock).
// Flight code talks to this interface. It never knows if the other side is the simulator or real hardware.
#pragma once
#include <array>
#include <cstdint>
#include "gps_sample.h"
#include "mag_sample.h"
#include "vec3.h"

struct ImuSample {
    uint64_t t_us = 0;       // when the sample was taken, microseconds since start
    Vec3 gyro;               // how fast the drone is turning, rad/s, body frame (FRD)
    Vec3 accel;              // what an accelerometer feels, m/s^2, body frame (FRD)
    bool valid = false;      // false = no sample yet (flight code must not trust the numbers)
};

struct BaroSample {
    uint64_t t_us = 0;       // when this reading arrived, microseconds since start (it changes only when a NEW reading arrives)
    double pressure_pa = 0;  // air pressure, pascals
    bool valid = false;      // false = no reading yet
};

struct MotorCommand {
    std::array<double, 4> u{};   // 0 = stopped, 1 = full. Order: front_right, rear_left, front_left, rear_right
};

class Hal {
public:
    virtual ~Hal() = default;
    virtual uint64_t   now_us() const = 0;                       // the clock
    virtual ImuSample  read_imu() = 0;                           // newest gyro + accelerometer sample
    virtual void       write_motors(const MotorCommand& m) = 0;  // tell the motors what to do
    // Newest barometer reading. A HAL without a barometer returns the default: valid = false.
    virtual BaroSample read_baro() { return BaroSample{}; }
    // Newest compass reading, RAW (chip axes, microtesla). A HAL without a compass returns the default: valid = false.
    virtual MagSample  read_mag() { return MagSample{}; }
    // Newest GPS fix. A HAL without a GPS returns the default: valid = false.
    virtual GpsSample  read_gps() { return GpsSample{}; }
};
