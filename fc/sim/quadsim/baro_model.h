// baro_model.h: a fake barometer chip. Turns the TRUE height into the pressure reading a real chip would give:
// new readings only at the chip's own rate, a little late, with random noise and a slow wander (drift).
#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>
#include "atmosphere.h"
#include "cfg.h"
#include "hal.h"
#include "rng.h"

struct BaroParams {                  // all zero = a perfect chip (the pressure is exact and not delayed)
    double noise_pa = 0;             // random error per reading, one standard deviation, Pa
    double drift_pa_per_sqrt_s = 0;  // slow wander strength (a "random walk"): typical size after T seconds = this * sqrt(T)
    double delay_s = 0;              // the reading describes the world this long ago (0 to 1 s)
    double ground_pa = atmosphere::SEA_LEVEL_PA;   // pressure at height 0 (the take-off spot)

    static BaroParams from_cfg(const Cfg& c) {
        BaroParams p;
        p.noise_pa            = c.num("baro.noise_pa");
        p.drift_pa_per_sqrt_s = c.num("baro.drift_pa_per_sqrt_s");
        p.delay_s             = c.num("baro.delay_s");
        p.ground_pa           = c.num("baro.ground_pa");
        if (p.noise_pa < 0 || p.drift_pa_per_sqrt_s < 0) throw std::runtime_error("baro noise and drift must not be negative");
        if (!(p.delay_s >= 0 && p.delay_s <= 1.0))       throw std::runtime_error("baro.delay_s must be between 0 and 1");
        if (!(p.ground_pa > 50000 && p.ground_pa < 110000)) throw std::runtime_error("baro.ground_pa must be between 50000 and 110000");
        return p;
    }
};

// How many new readings per second the chip gives (vehicle.cfg: the board's driver needs this too).
inline double baro_rate_from_cfg(const Cfg& c) {
    double r = c.num("baro.rate_hz");
    if (!(r >= 1 && r <= 200)) throw std::runtime_error("baro.rate_hz must be between 1 and 200");
    return r;
}

class BaroModel {
public:
    BaroModel(const BaroParams& p, double rate_hz, uint64_t seed)
        : p_(p), period_us_((uint64_t)std::llround(1e6 / rate_hz)), next_us_(period_us_), rng_(seed * 3 + 11) {}

    // Call once per flight tick with the time and the TRUE height above the take-off spot (m).
    // Returns true when a NEW reading was made on this call; it is then in sample().
    bool update(uint64_t t_us, double true_height_m) {
        hist_.push_back({t_us, true_height_m});
        const uint64_t keep_us = (uint64_t)(p_.delay_s * 1e6) + 2 * period_us_ + 10000;
        while (hist_.size() > 2 && t_us - hist_[1].t_us > keep_us) hist_.erase(hist_.begin());   // forget what is too old to matter
        if (t_us < next_us_) return false;
        next_us_ += period_us_;
        const double dt = (double)period_us_ * 1e-6;
        drift_ += p_.drift_pa_per_sqrt_s * std::sqrt(dt) * rng_.gauss();             // a random walk step
        const double h = height_at(t_us, p_.delay_s);                                 // the world as it was a moment ago
        sample_.pressure_pa = atmosphere::pressure_at(h, p_.ground_pa) + drift_ + p_.noise_pa * rng_.gauss();
        sample_.t_us = t_us;  sample_.valid = true;
        return true;
    }
    const BaroSample& sample() const { return sample_; }
    double drift_pa() const { return drift_; }       // for tests and logs only: the flight code must never see this

private:
    struct Point { uint64_t t_us; double h; };
    double height_at(uint64_t now_us, double back_s) const {       // height `back_s` seconds ago (straight line between stored points)
        const double t = (double)now_us - back_s * 1e6;
        if (t <= (double)hist_.front().t_us) return hist_.front().h;
        for (size_t i = hist_.size() - 1; i > 0; --i)
            if ((double)hist_[i - 1].t_us <= t) {
                const double a = (double)hist_[i - 1].t_us, b = (double)hist_[i].t_us;
                const double f = b > a ? (t - a) / (b - a) : 0.0;
                return hist_[i - 1].h + f * (hist_[i].h - hist_[i - 1].h);
            }
        return hist_.front().h;
    }
    BaroParams p_;
    uint64_t period_us_, next_us_;
    Rng rng_;
    double drift_ = 0;
    std::vector<Point> hist_;
    BaroSample sample_;
};
