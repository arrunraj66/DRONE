// sensors.h: turns the simulator's PERFECT gyro and accelerometer values into realistic ones.
#pragma once
#include <stdexcept>
#include "cfg.h"
#include "rng.h"
#include "vec3.h"

struct SensorParams {                // all zero = perfect sensors
    double gyro_noise = 0;           // random error on every sample, rad/s (one standard deviation, at the loop rate)
    double accel_noise = 0;          // same for the accelerometer, m/s^2
    double gyro_bias_sigma = 0;      // size of the constant offset picked once per run, rad/s
    double accel_bias_sigma = 0;     // same for the accelerometer, m/s^2

    // Reads config/sim_sensors.cfg. A negative size is refused; a missing line is an error (no silent defaults).
    static SensorParams from_cfg(const Cfg& c) {
        SensorParams p;
        p.gyro_noise       = c.num("imu.gyro_noise_rads");
        p.accel_noise      = c.num("imu.accel_noise_ms2");
        p.gyro_bias_sigma  = c.num("imu.gyro_bias_sigma_rads");
        p.accel_bias_sigma = c.num("imu.accel_bias_sigma_ms2");
        if (p.gyro_noise < 0 || p.accel_noise < 0 || p.gyro_bias_sigma < 0 || p.accel_bias_sigma < 0)
            throw std::runtime_error("sensor noise and bias sizes must not be negative");
        return p;
    }
};

// Which random numbers the run uses (a whole number, 0 or more).
inline uint64_t seed_from_cfg(const Cfg& c) {
    double s = c.num("sim.seed");
    if (s < 0 || s != (double)(uint64_t)s) throw std::runtime_error("sim.seed must be a whole number, 0 or more");
    return (uint64_t)s;
}

class ImuModel {
public:
    ImuModel(const SensorParams& p, uint64_t seed)
        : p_(p), rng_gyro_(seed * 2 + 1), rng_accel_(seed * 2 + 2) {      // each sensor has its OWN random stream
        gyro_bias_  = Vec3{rng_gyro_.gauss(),  rng_gyro_.gauss(),  rng_gyro_.gauss()}  * p.gyro_bias_sigma;
        accel_bias_ = Vec3{rng_accel_.gauss(), rng_accel_.gauss(), rng_accel_.gauss()} * p.accel_bias_sigma;
    }
    Vec3 gyro(Vec3 truth) {
        return truth + gyro_bias_ + Vec3{rng_gyro_.gauss(), rng_gyro_.gauss(), rng_gyro_.gauss()} * p_.gyro_noise;
    }
    Vec3 accel(Vec3 truth) {
        return truth + accel_bias_ + Vec3{rng_accel_.gauss(), rng_accel_.gauss(), rng_accel_.gauss()} * p_.accel_noise;
    }
    Vec3 gyro_bias() const { return gyro_bias_; }       // for tests and logs only: the flight code must never see this
    Vec3 accel_bias() const { return accel_bias_; }
private:
    SensorParams p_;
    Rng  rng_gyro_, rng_accel_;
    Vec3 gyro_bias_, accel_bias_;
};
