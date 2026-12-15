// attitude_ctrl.h: attitude loop. Turns "how far am I from where I want to point" into "how fast should I turn".
#pragma once
#include "attitude.h"

struct AttitudeParams {
    // P gain: wanted turning rate (rad/s) per radian of error. 5 means: fix the error with a time constant of 0.2 s.
    // Kept well below the rate loop's own speed, so the rate loop can keep up. Starting values, tune for yours.
    double roll_angle_p  = 5.0;
    double pitch_angle_p = 5.0;
    double yaw_angle_p   = 2.0;     // yaw has less turning power than roll and pitch, so it is gentler
    // The fastest turning rate we ever ask for (rad/s).
    double max_roll_rate  = 3.5;    // about 200 degrees per second
    double max_pitch_rate = 3.5;
    double max_yaw_rate   = 1.5;    // about 86 degrees per second
};

class AttitudeController {
public:
    explicit AttitudeController(const AttitudeParams& p = AttitudeParams{}) : p_(p) {}
    // Returns the wanted turning rates (rad/s, drone's own axes). They are meant for the rate loop's target.
    Vec3 update(Quat q_est, Quat q_target) const;
    void set_params(const AttitudeParams& p) { p_ = p; }  // live tuning
private:
    AttitudeParams p_;
};
