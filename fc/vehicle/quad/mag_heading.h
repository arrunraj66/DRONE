// mag_heading.h: turns raw compass readings into a heading (which way the nose points, from magnetic north).
// Flight-side code: it knows nothing about the simulator. It uses the mount turn and the calibration offset from vehicle.cfg.
#pragma once
#include <cmath>
#include "hal.h"
#include "mag_mount.h"

class MagHeading {
public:
    explicit MagHeading(const MagMount& mount) : mount_(mount) {}

    void set_mount(const MagMount& m) { mount_ = m; }   // a new calibration: used from the next reading on

    // Call every flight tick with Hal::read_mag(). Only NEW readings count (a reading is new when its time stamp changes).
    void update(const MagSample& s) {
        if (!s.valid || (have_ && s.t_us == last_t_us_)) return;
        have_ = true;  last_t_us_ = s.t_us;
        field_body_ = mount_.to_body(s.field_ut);      // raw chip axes -> body axes, calibration offset removed
    }
    bool ready() const { return have_; }
    uint64_t last_us() const { return last_t_us_; }           // when the newest reading arrived
    Vec3 field_body_ut() const { return field_body_; }

    // Heading from magnetic north, radians, 0 = north, positive = nose turned to the east (clockwise seen from above).
    // roll and pitch (radians) tell how much the drone is tilted: the chip must be "levelled" in the maths first,
    // otherwise the downward part of the earth's field leaks into the heading as soon as the drone tilts.
    double heading_rad(double roll, double pitch) const {
        const double cr = std::cos(roll), sr = std::sin(roll), cp = std::cos(pitch), sp = std::sin(pitch);
        const double bx = field_body_.x, by = field_body_.y, bz = field_body_.z;
        const double hx = bx * cp + by * sr * sp + bz * cr * sp;     // the field along the ground, forward part
        const double hy = by * cr - bz * sr;                          // the field along the ground, right part
        return std::atan2(-hy, hx);
    }
private:
    MagMount mount_;
    bool have_ = false;
    uint64_t last_t_us_ = 0;
    Vec3 field_body_;
};
