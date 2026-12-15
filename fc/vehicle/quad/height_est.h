// height_est.h: how high are we, and how fast are we going up?
//
// Neither sensor can answer on its own. The barometer knows the height but is noisy and slow. The
// accelerometer is fast and smooth but says nothing about height: to get there you have to add it up twice,
// and the smallest constant error in it turns into a height that runs away. So each is used for what it is
// good at: the accelerometer carries the estimate between barometer readings, and every barometer reading
// nudges it back. A third number quietly learns the accelerometer's own constant error, which is what stops
// the running away.
//
// Flight-side code. It knows the Hal, never the simulator.
#pragma once
#include <cmath>
#include "baro_height.h"
#include "hal.h"
#include "quat.h"

struct HeightEstParams {
    // How fast the barometer is allowed to pull the estimate about, in rad/s. Bigger = trusts the barometer
    // more and so follows it (noise and all); smaller = smoother but slower to notice a real change.
    // The three gains below come from putting all three poles of the filter at this one speed.
    double bandwidth = 1.5;
    double max_jump_m = 20.0;        // a barometer reading further than this from the estimate is a glitch: ignored
};

class HeightEstimator {
public:
    explicit HeightEstimator(const HeightEstParams& p = HeightEstParams{}) : p_(p) {}

    // Every IMU sample: carry the estimate forward using the accelerometer.
    // `attitude` is the estimator's current guess at which way the drone is pointing (body -> world NED).
    void predict(const ImuSample& imu, Quat attitude) {
        if (!imu.valid) return;
        if (!have_imu_) { have_imu_ = true;  last_us_ = imu.t_us;  return; }
        const double dt = (imu.t_us - last_us_) * 1e-6;
        last_us_ = imu.t_us;
        if (dt <= 0 || dt > 0.1) return;                       // a silly gap: skip rather than guess
        // The accelerometer feels thrust, not gravity. Turning it into the world and adding gravity back in
        // leaves the drone's real acceleration. In NED, z points DOWN, so going UP is minus z.
        const Vec3 a_ned = rotate(attitude, imu.accel) + Vec3{0, 0, G};
        const double a_up = -a_ned.z - bias_;
        height_m_ += vel_up_ * dt + 0.5 * a_up * dt * dt;
        vel_up_   += a_up * dt;
    }

    // Every flight tick, with Hal::read_baro(). Only genuinely new readings do anything.
    void correct(const BaroSample& s) {
        baro_.update(s);
        if (!baro_.ready()) return;
        if (!started_) { height_m_ = baro_.height_m();  vel_up_ = 0;  bias_ = 0;  started_ = true;  last_baro_us_ = s.t_us;  return; }
        if (s.t_us == last_baro_us_) return;
        const double dt = (s.t_us - last_baro_us_) * 1e-6;
        last_baro_us_ = s.t_us;
        if (dt <= 0 || dt > 1.0) return;
        const double err = baro_.height_m() - height_m_;
        if (std::fabs(err) > p_.max_jump_m) return;            // a glitched reading: leave the estimate alone
        // Three poles at `bandwidth` give these three gains. The last one is what learns the accelerometer's
        // constant error, so the height stops drifting away instead of creeping off for ever.
        const double w = p_.bandwidth;
        height_m_ += 3 * w * err * dt;
        vel_up_   += 3 * w * w * err * dt;
        bias_     -= w * w * w * err * dt;
    }

    bool   ready() const      { return started_; }     // false until the barometer has learned its reference
    double height_m() const   { return height_m_; }    // metres above where the drone started, up is positive
    double climb_mps() const  { return vel_up_; }      // metres per second, up is positive
    double accel_bias() const { return bias_; }        // what it thinks the accelerometer is out by, m/s^2
    double baro_height_m() const { return baro_.height_m(); }   // the raw barometer, for comparison

private:
    static constexpr double G = 9.80665;
    HeightEstParams p_;
    BaroHeight baro_;
    double height_m_ = 0, vel_up_ = 0, bias_ = 0;
    uint64_t last_us_ = 0, last_baro_us_ = 0;
    bool have_imu_ = false, started_ = false;
};
