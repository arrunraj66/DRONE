// pos_ctrl.h: hold a spot on the map, or fly to one (piece 40).
//   distance to the spot  ->  (P)  wanted ground speed  ->  (P + I)  wanted sideways push  ->  lean angles
// A sideways push of `a` m/s^2 needs a lean of atan(a / g): the thrust is (about) g upward, so tilting it by that angle
// leaves a / g of it pointing sideways. The lean is limited, so the drone can never be asked to tip over.
#pragma once
#include <algorithm>
#include <cmath>

struct PosParams {
    double pos_p     = 0.8;    // (m/s) per metre: 1 m away -> wants to move at 0.8 m/s towards the spot
    double speed_max = 5.0;    // m/s over the ground, however far away the spot is
    double vel_p     = 1.5;    // (m/s^2) per (m/s) of speed error
    double vel_i     = 0.4;     // learns a steady push (wind, a lean the estimator cannot see): (m/s^2) per (m/s) per second
    double vel_i_max = 2.0;    // m/s^2: the most the learned push may grow to
    double tilt_max  = 0.35;   // rad: never lean further than this (0.35 rad = 20 degrees)
};

class PositionController {
public:
    explicit PositionController(const PosParams& p = PosParams{}) : p_(p) {}
    void set_params(const PosParams& p) { p_ = p; }
    void reset() { in_ = ie_ = 0; }

    // Position and speed are where we are (north, east); target is where to be. Returns the wanted push in an_out, ae_out
    // (m/s^2, world axes, north and east). Hold the roll and pitch limit in `tilt_max`.
    void update(double pn, double pe, double vn, double ve, double tn, double te, double dt, double& an_out, double& ae_out) {
        double en = tn - pn, ee = te - pe;
        const double dist = std::hypot(en, ee);
        double wn = p_.pos_p * en, we = p_.pos_p * ee;
        const double sp = std::hypot(wn, we);
        if (sp > p_.speed_max) { wn *= p_.speed_max / sp;  we *= p_.speed_max / sp; }
        (void)dist;
        double an = p_.vel_p * (wn - vn) + in_, ae = p_.vel_p * (we - ve) + ie_;
        const double amax = G * std::tan(p_.tilt_max);
        const double m = std::hypot(an, ae);
        const bool saturated = m > amax;
        if (saturated) { an *= amax / m;  ae *= amax / m; }
        if (!saturated && dt > 0) {                              // learn only while the lean limit is not in the way
            in_ = std::clamp(in_ + p_.vel_i * (wn - vn) * dt, -p_.vel_i_max, p_.vel_i_max);
            ie_ = std::clamp(ie_ + p_.vel_i * (we - ve) * dt, -p_.vel_i_max, p_.vel_i_max);
        }
        an_out = an;  ae_out = ae;
    }
    double learned_n() const { return in_; }
    double learned_e() const { return ie_; }
private:
    static constexpr double G = 9.80665;
    PosParams p_;
    double in_ = 0, ie_ = 0;
};
