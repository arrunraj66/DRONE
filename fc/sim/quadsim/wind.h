// wind.h: moving air. Everything aerodynamic cares about how fast the drone moves THROUGH THE AIR, not how
// fast it moves over the ground, and those two are only the same when the air is still.
#pragma once
#include <cmath>
#include "rng.h"
#include "vec3.h"

struct WindParams {
    double speed_mps = 0;        // how hard the steady wind blows
    double from_deg = 0;         // where it blows FROM, like a weather report: 0 = from the north, 90 = from the east
    double gust_mps = 0;         // how much the gusts wander either side of the steady wind (one standard deviation)
    double gust_time_s = 2.0;    // how long a gust lasts: small = sharp and twitchy, large = long slow swings
    bool on() const { return speed_mps != 0 || gust_mps > 0; }
};

// The wind right now. The steady part never changes; the gusty part is a random walk that is pulled back
// towards zero, so it wanders without ever running away. Call update() once per simulator step.
class Wind {
public:
    explicit Wind(uint64_t seed = 12345) : rng_(seed) {}

    // Where the air is going, in world NED. A wind FROM the north blows TOWARDS the south, so x is negative.
    Vec3 velocity(const WindParams& p) const {
        const double r = p.from_deg * 3.14159265358979 / 180.0;
        return Vec3{-p.speed_mps * std::cos(r) + gust_.x, -p.speed_mps * std::sin(r) + gust_.y, gust_.z};
    }

    void update(const WindParams& p, double dt) {
        if (p.gust_mps <= 0 || p.gust_time_s <= 0) { gust_ = {0, 0, 0}; return; }
        // A first-order filter: each step the gust forgets a little of itself and takes in a little fresh
        // noise. keep = how much it remembers. The noise is scaled so that, left running, the wandering
        // settles at a spread of exactly gust_mps.
        const double keep = std::exp(-dt / p.gust_time_s);
        const double kick = p.gust_mps * std::sqrt(1 - keep * keep);
        gust_.x = gust_.x * keep + kick * rng_.gauss();
        gust_.y = gust_.y * keep + kick * rng_.gauss();
        gust_.z = gust_.z * keep + kick * rng_.gauss() * 0.5;   // up and down gusts are gentler than sideways ones
    }

    Vec3 gust() const { return gust_; }
    void reset() { gust_ = {0, 0, 0}; }

private:
    Rng  rng_;
    Vec3 gust_{0, 0, 0};
};
