// gps_model.h: a fake GPS receiver. Turns the TRUE position and speed into the fix a real receiver would give:
// new fixes only at the receiver's own rate, a little late, with random noise and a slow wander, and no fix at all
// during the first seconds after power-on.
#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>
#include "cfg.h"
#include "geo.h"
#include "gps_sample.h"
#include "rng.h"

struct GpsParams {               // all noise zero, no delay, fix at once = a perfect receiver
    geo::Origin origin;                  // where the take-off spot is on earth
    double pos_noise_h_m = 0, pos_noise_v_m = 0, vel_noise_ms = 0;
    double drift_m_per_sqrt_s = 0;
    double delay_s = 0;
    double fix_after_s = 0;
    int    satellites = 12;

    static GpsParams from_cfg(const Cfg& c) {
        GpsParams p;
        p.origin.lat_deg = c.num("gps.origin_lat_deg");
        p.origin.lon_deg = c.num("gps.origin_lon_deg");
        p.origin.alt_m   = c.num("gps.origin_alt_m");
        p.pos_noise_h_m  = c.num("gps.pos_noise_h_m");
        p.pos_noise_v_m  = c.num("gps.pos_noise_v_m");
        p.vel_noise_ms   = c.num("gps.vel_noise_ms");
        p.drift_m_per_sqrt_s = c.num("gps.drift_m_per_sqrt_s");
        p.delay_s        = c.num("gps.delay_s");
        p.fix_after_s    = c.num("gps.fix_after_s");
        p.satellites     = (int)std::lround(c.num("gps.satellites"));
        if (!(std::fabs(p.origin.lat_deg) <= 85)) throw std::runtime_error("gps.origin_lat_deg must be between -85 and 85");
        if (!(std::fabs(p.origin.lon_deg) <= 180)) throw std::runtime_error("gps.origin_lon_deg must be between -180 and 180");
        if (!(p.origin.alt_m > -500 && p.origin.alt_m < 9000)) throw std::runtime_error("gps.origin_alt_m must be between -500 and 9000");
        if (p.pos_noise_h_m < 0 || p.pos_noise_v_m < 0 || p.vel_noise_ms < 0 || p.drift_m_per_sqrt_s < 0)
            throw std::runtime_error("gps noise and drift must not be negative");
        if (!(p.delay_s >= 0 && p.delay_s <= 1.0)) throw std::runtime_error("gps.delay_s must be between 0 and 1");
        if (!(p.fix_after_s >= 0 && p.fix_after_s <= 600)) throw std::runtime_error("gps.fix_after_s must be between 0 and 600");
        if (p.satellites < 4 || p.satellites > 40) throw std::runtime_error("gps.satellites must be between 4 and 40");
        return p;
    }
};

inline double gps_rate_from_cfg(const Cfg& c) {
    double r = c.num("gps.rate_hz");
    if (!(r >= 1 && r <= 50)) throw std::runtime_error("gps.rate_hz must be between 1 and 50");
    return r;
}

class GpsModel {
public:
    GpsModel(const GpsParams& p, double rate_hz, uint64_t seed)
        : p_(p), period_us_((uint64_t)std::llround(1e6 / rate_hz)), next_us_(period_us_), rng_(seed * 7 + 23) {}

    // Call once per flight tick with the time, the TRUE position (north, east, down, metres from the take-off spot) and the TRUE speed.
    // Returns true when a NEW fix was made on this call; it is then in sample().
    bool update(uint64_t t_us, Vec3 true_pos_ned, Vec3 true_vel_ned) {
        hist_.push_back({t_us, true_pos_ned, true_vel_ned});
        const uint64_t keep_us = (uint64_t)(p_.delay_s * 1e6) + 2 * period_us_ + 10000;
        while (hist_.size() > 2 && t_us - hist_[1].t_us > keep_us) hist_.erase(hist_.begin());
        if (t_us < next_us_) return false;
        next_us_ += period_us_;
        const double dt = (double)period_us_ * 1e-6;
        const double step = p_.drift_m_per_sqrt_s * std::sqrt(dt);
        drift_ = drift_ + Vec3{step * rng_.gauss(), step * rng_.gauss(), step * rng_.gauss()};   // a random walk step on each axis
        sample_.t_us = t_us;  sample_.valid = true;
        if ((double)t_us * 1e-6 < p_.fix_after_s) { sample_.fix_type = 0;  sample_.satellites = 0;  sample_.lat_deg = sample_.lon_deg = sample_.alt_m = 0;  sample_.vel_ned = {0, 0, 0};  return true; }
        Point at = point_at(t_us, p_.delay_s);                                                    // the world as it was a moment ago
        Vec3 pos = at.pos + drift_ + Vec3{p_.pos_noise_h_m * rng_.gauss(), p_.pos_noise_h_m * rng_.gauss(), p_.pos_noise_v_m * rng_.gauss()};
        sample_.vel_ned = at.vel + Vec3{p_.vel_noise_ms * rng_.gauss(), p_.vel_noise_ms * rng_.gauss(), p_.vel_noise_ms * rng_.gauss()};
        geo::from_local(pos, p_.origin, sample_.lat_deg, sample_.lon_deg, sample_.alt_m);
        sample_.fix_type = 3;  sample_.satellites = p_.satellites;
        return true;
    }
    const GpsSample& sample() const { return sample_; }
    Vec3 drift_m() const { return drift_; }          // for tests and logs only: the flight code must never see this

private:
    struct Point { uint64_t t_us; Vec3 pos, vel; };
    Point point_at(uint64_t now_us, double back_s) const {         // position and speed `back_s` seconds ago (straight line between stored points)
        const double t = (double)now_us - back_s * 1e6;
        if (t <= (double)hist_.front().t_us) return hist_.front();
        for (size_t i = hist_.size() - 1; i > 0; --i)
            if ((double)hist_[i - 1].t_us <= t) {
                const Point &a = hist_[i - 1], &b = hist_[i];
                const double f = b.t_us > a.t_us ? (t - (double)a.t_us) / (double)(b.t_us - a.t_us) : 0.0;
                return {now_us, a.pos + (b.pos - a.pos) * f, a.vel + (b.vel - a.vel) * f};
            }
        return hist_.front();
    }
    GpsParams p_;
    uint64_t period_us_, next_us_;
    Rng rng_;
    Vec3 drift_{0, 0, 0};
    std::vector<Point> hist_;
    GpsSample sample_;
};
