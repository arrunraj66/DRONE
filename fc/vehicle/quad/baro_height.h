// baro_height.h: turns barometer pressure readings into a height above where the drone was when it started.
// Flight-side code: it knows nothing about the simulator. It must never assume the standard sea-level pressure:
// the weather changes that number, so it LEARNS the reference pressure from its first readings (drone standing still).
#pragma once
#include "atmosphere.h"
#include "hal.h"

struct BaroHeightParams {
    int reference_samples = 25;      // how many readings to average for the reference (25 readings = 0.5 s at 50 Hz)
};

class BaroHeight {
public:
    explicit BaroHeight(const BaroHeightParams& p = BaroHeightParams{}) : p_(p) {}

    // Call every flight tick with Hal::read_baro(). Only NEW readings count (a reading is new when its time stamp changes).
    void update(const BaroSample& s) {
        if (!s.valid || (have_last_ && s.t_us == last_t_us_)) return;
        have_last_ = true;  last_t_us_ = s.t_us;
        if (!ready_) {                                       // learning the reference: the drone must be standing still
            sum_pa_ += s.pressure_pa;
            if (++n_ >= p_.reference_samples) { ref_pa_ = sum_pa_ / n_;  ready_ = true; }
            return;
        }
        height_m_ = atmosphere::height_from_pressure(s.pressure_pa, ref_pa_);
        ++count_;
    }
    bool   ready() const { return ready_; }              // true once the reference is learned
    double height_m() const { return height_m_; }        // metres above the place where the reference was learned (0 until ready)
    double reference_pa() const { return ref_pa_; }
    int    readings_used() const { return count_; }      // readings turned into a height since the reference was learned
private:
    BaroHeightParams p_;
    bool ready_ = false, have_last_ = false;
    uint64_t last_t_us_ = 0;
    double sum_pa_ = 0, ref_pa_ = 0, height_m_ = 0;
    int n_ = 0, count_ = 0;
};
