// rate.h: rate controller. Compares "how fast I want to turn" with "how fast the gyro says I am turning".
#pragma once
#include "vec3.h"

struct RateParams {
    // P: push harder the bigger the gap. I: also push harder the longer the gap lasts (removes steady offsets).
    // Units: motor push per (rad/s). Starting values worked out for the example vehicle; tune for yours.
    double roll_rate_p  = 0.03,  roll_rate_i  = 0.06;
    double pitch_rate_p = 0.03,  pitch_rate_i = 0.06;
    double yaw_rate_p   = 0.20,  yaw_rate_i   = 0.20;
    double i_limit      = 0.10;                    // the I part may never push by more than this
};

class RateController {
public:
    explicit RateController(const RateParams& p = RateParams{}) : p_(p) {}
    // target and gyro in rad/s (body frame), dt in seconds. Returns the roll, pitch, yaw pushes for the mixer.
    Vec3 update(Vec3 target, Vec3 gyro, double dt);
    void reset() { integ_ = Vec3{}; }
    void set_params(const RateParams& p) { p_ = p; }      // live tuning: the I part is kept
    Vec3 integrator() const { return integ_; }
private:
    RateParams p_;
    Vec3 integ_;                                   // the I part, already multiplied by the I gains
};
