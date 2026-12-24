// est.h: attitude estimator. Works out which way the drone is tilted from the gyro and accelerometer.
// Idea: the gyro is smooth but drifts; the accelerometer is noisy but knows where "up" is. Use each for what it is good at.
#pragma once
#include "hal.h"
#include "quat.h"

struct EstParams {
    double tilt_gain  = 2.0;    // how hard the accelerometer pulls the estimate toward "up" (1/s). Bigger = trusts accel more
    double bias_gain  = 0.5;    // how fast the filter learns the gyro's constant offset (1/s^2)
    double ground_tilt_gain = 1.0;   // the same two, used only while resting on the ground, where the
    double ground_bias_gain = 0.3;   // accelerometer can be trusted
    double accel_gate = 0.25;   // ignore the accelerometer when its length differs from 1 g by more than this fraction
};

class AttitudeEstimator {
public:
    explicit AttitudeEstimator(const EstParams& p = EstParams{}) : p_(p) {}

    void update(const ImuSample& imu, bool resting = false);   // call once per IMU sample

    Quat  attitude() const  { return q_; }           // body -> world (NED), same convention as the simulator
    Vec3  gyro_bias() const { return bias_; }        // what the filter currently thinks the gyro offset is
    bool  ready() const     { return started_; }
    void  set_attitude(Quat q) { q_ = q; started_ = true; }   // start from a chosen attitude (used in tests)
    // Turn the estimate by a small rotation vector in WORLD axes (what the GPS-based tilt fix asks for).
    // learn: fraction of that turn also taken as a gyro offset, so the same turn is not needed again next second.
    void  rotate_world(Vec3 rotvec, double learn);
private:
    EstParams p_;
    Quat      q_;
    Vec3      bias_;
    uint64_t  last_us_ = 0;
    bool      started_ = false;
};
