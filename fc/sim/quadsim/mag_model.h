// mag_model.h: a fake compass chip. Turns the drone's TRUE attitude into the reading a real chip would give:
// the earth's field seen from the drone's own axes, plus the constant field of metal on the drone, plus noise,
// and new readings only at the chip's own rate.
#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include "cfg.h"
#include "mag_mount.h"
#include "mag_sample.h"
#include "rng.h"

struct MagParams {
    double horizontal_ut = 30;       // earth's field along the ground, microtesla
    double declination_deg = 0;      // true north to magnetic north, east positive
    double inclination_deg = 0;      // dip of the field into the ground
    double noise_ut = 0;             // random error per reading, one standard deviation
    Vec3   hard_iron_ut{0, 0, 0};    // constant field made by the drone itself, in chip axes (0 = a perfect clean chip)

    // The earth's field in the WORLD frame (x north, y east, z down), microtesla.
    Vec3 world_field() const {
        const double D2R = 3.14159265358979 / 180.0;
        return {horizontal_ut * std::cos(declination_deg * D2R),
                horizontal_ut * std::sin(declination_deg * D2R),
                horizontal_ut * std::tan(inclination_deg * D2R)};
    }
    static MagParams from_cfg(const Cfg& c) {
        MagParams p;
        p.horizontal_ut   = c.num("mag.horizontal_ut");
        p.declination_deg = c.num("mag.declination_deg");
        p.inclination_deg = c.num("mag.inclination_deg");
        p.noise_ut        = c.num("mag.noise_ut");
        p.hard_iron_ut    = {c.num("mag.hard_iron_x_ut"), c.num("mag.hard_iron_y_ut"), c.num("mag.hard_iron_z_ut")};
        if (!(p.horizontal_ut > 1 && p.horizontal_ut < 60)) throw std::runtime_error("mag.horizontal_ut must be between 1 and 60");
        if (!(std::fabs(p.declination_deg) <= 180))          throw std::runtime_error("mag.declination_deg must be between -180 and 180");
        if (!(std::fabs(p.inclination_deg) < 90))            throw std::runtime_error("mag.inclination_deg must be between -90 and 90 (not including 90)");
        if (!(p.noise_ut >= 0))                              throw std::runtime_error("mag.noise_ut must not be negative");
        return p;
    }
};

inline double mag_rate_from_cfg(const Cfg& c) {
    double r = c.num("mag.rate_hz");
    if (!(r >= 1 && r <= 200)) throw std::runtime_error("mag.rate_hz must be between 1 and 200");
    return r;
}

class MagModel {
public:
    MagModel(const MagParams& p, const MagMount& mount, double rate_hz, uint64_t seed)
        : p_(p), mount_(mount), period_us_((uint64_t)std::llround(1e6 / rate_hz)), next_us_(period_us_), rng_(seed * 5 + 17) {}

    // Call once per flight tick with the time and the TRUE attitude (q turns body axes into world axes).
    // Returns true when a NEW reading was made on this call; it is then in sample().
    bool update(uint64_t t_us, Quat q_world_from_body) {
        if (t_us < next_us_) return false;
        next_us_ += period_us_;
        const Vec3 body = rotate_inverse(q_world_from_body, p_.world_field());   // the earth's field written in the drone's axes
        Vec3 raw = mount_.to_sensor(body) + p_.hard_iron_ut;                      // as the turned chip sees it, plus the metal on the drone
        raw = raw + Vec3{rng_.gauss(), rng_.gauss(), rng_.gauss()} * p_.noise_ut;
        sample_.field_ut = raw;  sample_.t_us = t_us;  sample_.valid = true;
        return true;
    }
    const MagSample& sample() const { return sample_; }

private:
    MagParams p_;
    MagMount mount_;
    uint64_t period_us_, next_us_;
    Rng rng_;
    MagSample sample_;
};
