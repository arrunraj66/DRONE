// height_ctrl.h: hold a height. Two loops, one inside the other, because that is the honest shape of it:
//   outer  "I am 2 m too low"      -> "so climb at 2 m/s"      (a plain P, with a speed limit)
//   inner  "I want to climb 2 m/s but I am climbing 0.5" -> "so push harder"   (a PI around hover throttle)
// The outer loop decides WHAT TO DO, the inner loop makes it happen. Splitting them is what lets the climb
// rate be limited to something comfortable instead of the drone leaping at every target change.
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>

struct HeightParams {
    double height_p    = 1.0;    // per second: 1 m too low -> ask to climb at 1 m/s
    double climb_up_max   = 3.0; // the fastest it will ask to go up, m/s
    double climb_down_max = 1.5; // and down. Going down is kept gentler: a drone that drops fast falls into its own wash
    double climb_p     = 0.045;  // throttle per (m/s) of climb-rate error. See the note below for where this comes from
    double climb_i     = 0.05;   // the same per (m/s) per second: this is what absorbs a wrong hover throttle
    double i_limit     = 0.25;   // the I part may never move the throttle by more than this
    double throttle_min = 0.05, throttle_max = 1.0;
};
// Where climb_p comes from: near a hover, thrust goes with the square of the throttle, so pushing the stick
// by a fraction x above hover gives about 2 g x of extra upward acceleration, which for a hover throttle
// near 0.43 is roughly 45 m/s^2 per unit of throttle. Asking for about 2 m/s^2 per (m/s) of error, a
// comfortable half-second velocity loop, gives 2 / 45 = 0.045.

class HeightController {
public:
    explicit HeightController(const HeightParams& p = HeightParams{}) : p_(p) {}

    void reset(double hover_throttle) { integ_ = 0;  hover_ = hover_throttle; }
    void set_params(const HeightParams& p) { p_ = p; }    // live tuning: the I part and the hover throttle are kept

    // Returns the throttle (0..1) for a drone that is at `height_m`, climbing at `climb_mps`,
    // and wants to be at `target_m`. Give `climb_target_override` to command a climb rate directly
    // (used by taking off and landing); pass NaN to let the outer loop decide.
    double update(double height_m, double climb_mps, double target_m, double dt,
                  double climb_target_override = std::numeric_limits<double>::quiet_NaN()) {
        double want_climb = climb_target_override;
        if (std::isnan(want_climb))
            want_climb = std::clamp(p_.height_p * (target_m - height_m), -p_.climb_down_max, p_.climb_up_max);
        last_want_climb_ = want_climb;

        const double err = want_climb - climb_mps;
        double out = hover_ + p_.climb_p * err + integ_;
        // Only let the I part grow while the throttle is not already pinned at an end, or it winds up and
        // then overshoots badly on the way back (the classic mistake).
        const bool pinned = (out >= p_.throttle_max && err > 0) || (out <= p_.throttle_min && err < 0);
        if (dt > 0 && !pinned) {
            integ_ = std::clamp(integ_ + p_.climb_i * err * dt, -p_.i_limit, p_.i_limit);
            out = hover_ + p_.climb_p * err + integ_;
        }
        return std::clamp(out, p_.throttle_min, p_.throttle_max);
    }
    double wanted_climb() const { return last_want_climb_; }
    double integrator() const { return integ_; }
private:
    HeightParams p_;
    double integ_ = 0, hover_ = 0, last_want_climb_ = 0;
};
