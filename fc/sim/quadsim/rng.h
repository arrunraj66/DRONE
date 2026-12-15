// rng.h: our own small random-number generator, so the same seed gives the same numbers on every computer.
// (The standard library's generators are allowed to differ between compilers, which would break repeatability.)
#pragma once
#include <cmath>
#include <cstdint>

class Rng {
public:
    explicit Rng(uint64_t seed) : s_(seed) {}

    double uniform() {                                   // a number strictly between 0 and 1
        return ((next() >> 11) + 0.5) * (1.0 / 9007199254740992.0);
    }
    double gauss() {                                     // "bell curve" number: mean 0, spread (std dev) 1
        if (have_spare_) { have_spare_ = false; return spare_; }
        double u1 = uniform(), u2 = uniform();
        double r = std::sqrt(-2.0 * std::log(u1)), th = 6.283185307179586 * u2;
        spare_ = r * std::sin(th);  have_spare_ = true;  // Box-Muller makes numbers in pairs; keep the second one
        return r * std::cos(th);
    }
private:
    uint64_t next() {                                    // splitmix64: a well-known mixing recipe
        uint64_t z = (s_ += 0x9E3779B97F4A7C15ULL);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    uint64_t s_;
    double   spare_ = 0;
    bool     have_spare_ = false;
};
