// nav_est.h: where are we on the ground (north, east), how fast are we going, and which way is REALLY level? (piece 40)
//
// Two jobs that turn out to be one.
//
// 1) Position and speed: the accelerometer carries the estimate between GPS fixes (add it up once for speed, twice
//    for position), and every GPS fix pulls the estimate back. Same idea as the height estimator, in two directions.
//
// 2) The tilt fix. A drone that leans sideways is pushed sideways, and an accelerometer cannot tell: in a hover it
//    always reads "straight along the thrust", lean or no lean. That is why a gyro-only estimate could slowly lean
//    over without noticing. The GPS notices: if the speed it measures keeps disagreeing with the speed the
//    accelerometer predicts, then the attitude is wrong by exactly that much sideways push. So the disagreement is
//    turned into a small, slow turn of the attitude estimate (and into a learned gyro offset). No GPS speed, no fix.
//
// Flight-side code: knows the Hal, never the simulator. The first good GPS fix becomes the (0, 0) of the map.
#pragma once
#include <algorithm>
#include <cmath>
#include "geo.h"
#include "hal.h"
#include "quat.h"

struct NavEstParams {
    double vel_tau_s    = 0.5;    // how fast a GPS speed pulls the speed estimate (seconds; smaller = trusts GPS more)
    double pos_tau_s    = 3.0;    // same for GPS position
    double accel_learn  = 0.3;    // 1/s: how fast "speed keeps disagreeing" is turned into a sideways-push estimate
    double tilt_rate    = 0.25;   // 1/s: how fast that sideways push is turned into a turn of the attitude estimate
    double gyro_learn   = 0.1;    // fraction of that turn also learned as a gyro offset (0 = never learn it)
    double gps_delay_s  = 0.15;   // how old a fix is when it arrives. Kind B: known from the receiver's datasheet
    double timeout_s    = 1.5;    // no good fix for this long = the GPS is lost
};

class NavEstimator {
public:
    explicit NavEstimator(const NavEstParams& p = NavEstParams{}) : p_(p) {}
    void set_params(const NavEstParams& p) { p_ = p; }

    // Every IMU sample. Carries the estimate forward. `attitude` = body -> world. Returns a small rotation vector
    // (world axes) that the caller should apply to the attitude estimate: the tilt fix. {0,0,0} when there is no GPS.
    Vec3 predict(const ImuSample& imu, Quat attitude) {
        if (!imu.valid) return {};
        if (!have_imu_) { have_imu_ = true;  last_us_ = imu.t_us;  return {}; }
        const double dt = (imu.t_us - last_us_) * 1e-6;
        last_us_ = imu.t_us;
        if (dt <= 0 || dt > 0.1) return {};
        if (!started_) return {};
        const Vec3 f = rotate(attitude, imu.accel);              // what the accelerometer feels, in world axes
        const double an = f.x - bn_, ae = f.y - be_;             // sideways acceleration, minus the learned push error
        pn_ += vn_ * dt + 0.5 * an * dt * dt;   pe_ += ve_ * dt + 0.5 * ae * dt * dt;
        vn_ += an * dt;                         ve_ += ae * dt;
        hist_push({imu.t_us, pn_, pe_, vn_, ve_});
        while (h_n_ > 2 && imu.t_us - hist_[h_first_].t_us > 1000000) { h_first_ = (h_first_ + 1) % HIST_N;  --h_n_; }

        Vec3 rho{};
        if (healthy()) {
            // A turn rho (world axes) changes the acceleration the attitude predicts by rho x f. To cancel the push
            // error b we need rho x f = -b, whose smallest solution is  rho = (b x f) / |f|^2.
            const double n2 = dot(f, f);
            if (n2 > 1.0) {
                const Vec3 b{bn_, be_, 0};
                rho = cross(b, f) * (p_.tilt_rate * dt / n2);
                const double keep = 1.0 - p_.tilt_rate * dt;     // what was just turned away is no longer owed
                bn_ *= keep;  be_ *= keep;
            }
        }
        return rho;
    }

    // Every flight tick, with Hal::read_gps(). Only genuinely new fixes do anything.
    void correct(const GpsSample& s) {
        if (!s.valid || s.t_us == last_gps_us_) return;
        last_gps_us_ = s.t_us;
        if (s.fix_type < 3) return;                              // no fix: the numbers mean nothing
        const bool was_healthy = healthy();
        if (!started_) {
            origin_.lat_deg = s.lat_deg;  origin_.lon_deg = s.lon_deg;  origin_.alt_m = s.alt_m;
            pn_ = pe_ = 0;  vn_ = s.vel_ned.x;  ve_ = s.vel_ned.y;  bn_ = be_ = 0;
            started_ = true;  last_fix_us_ = s.t_us;  h_n_ = 0;  h_first_ = 0;  return;
        }
        const Vec3 pos = geo::to_local(s.lat_deg, s.lon_deg, s.alt_m, origin_);
        const double dt_fix = std::clamp((s.t_us - last_fix_us_) * 1e-6, 0.02, 1.0);
        last_fix_us_ = s.t_us;
        if (!was_healthy) {                                      // the GPS was gone and is back: believe it outright
            pn_ = pos.x;  pe_ = pos.y;  vn_ = s.vel_ned.x;  ve_ = s.vel_ned.y;  h_n_ = 0;  h_first_ = 0;  return;
        }
        // The fix describes the world a moment ago, so compare it with what we believed THEN.
        double pn0 = pn_, pe0 = pe_, vn0 = vn_, ve0 = ve_;
        const uint64_t then = s.t_us > (uint64_t)(p_.gps_delay_s * 1e6) ? s.t_us - (uint64_t)(p_.gps_delay_s * 1e6) : 0;
        for (int k = h_n_ - 1; k >= 0; --k) {
            const H& h = hist_[(h_first_ + k) % HIST_N];
            if (h.t_us <= then) { pn0 = h.pn;  pe0 = h.pe;  vn0 = h.vn;  ve0 = h.ve;  break; }
        }
        const double ev_n = s.vel_ned.x - vn0, ev_e = s.vel_ned.y - ve0;
        const double ep_n = pos.x - pn0,       ep_e = pos.y - pe0;
        const double gv = 1.0 - std::exp(-dt_fix / p_.vel_tau_s), gp = 1.0 - std::exp(-dt_fix / p_.pos_tau_s);
        vn_ += gv * ev_n;  ve_ += gv * ev_e;
        pn_ += gp * ep_n;  pe_ += gp * ep_e;
        // Speed that keeps coming out too fast means the accelerometer-and-attitude pair predicted too much push.
        bn_ -= p_.accel_learn * ev_n * dt_fix;   be_ -= p_.accel_learn * ev_e * dt_fix;
        bn_ = std::clamp(bn_, -3.0, 3.0);        be_ = std::clamp(be_, -3.0, 3.0);
    }

    bool   ready() const    { return started_; }                 // has had at least one good fix
    // Good now: a fix arrived recently. When false, position and speed are not to be flown by.
    bool   healthy() const  { return started_ && (last_us_ <= last_fix_us_ || last_us_ - last_fix_us_ < (uint64_t)(p_.timeout_s * 1e6)); }
    double north_m() const  { return pn_; }
    double east_m() const   { return pe_; }
    double vel_n() const    { return vn_; }
    double vel_e() const    { return ve_; }
    double push_err_n() const { return bn_; }                    // what it thinks the sideways push is out by, m/s^2
    double push_err_e() const { return be_; }
    const geo::Origin& origin() const { return origin_; }       // where (0, 0) is on earth: the first fix
    // A latitude and longitude, in metres north and east of (0, 0)
    void to_local(double lat_deg, double lon_deg, double& north_m, double& east_m) const {
        const Vec3 v = geo::to_local(lat_deg, lon_deg, origin_.alt_m, origin_);  north_m = v.x;  east_m = v.y;
    }
private:
    struct H { uint64_t t_us; double pn, pe, vn, ve; };
    NavEstParams p_;
    geo::Origin origin_;
    // the last second of where we believed we were, newest last. A fixed ring: when full, the oldest is dropped.
    static constexpr int HIST_N = 1024;
    H hist_[HIST_N];
    int h_first_ = 0, h_n_ = 0;
    void hist_push(const H& h) {
        if (h_n_ == HIST_N) { h_first_ = (h_first_ + 1) % HIST_N;  --h_n_; }
        hist_[(h_first_ + h_n_) % HIST_N] = h;  ++h_n_;
    }
    double pn_ = 0, pe_ = 0, vn_ = 0, ve_ = 0, bn_ = 0, be_ = 0;
    uint64_t last_us_ = 0, last_gps_us_ = 0, last_fix_us_ = 0;
    bool have_imu_ = false, started_ = false;
};
