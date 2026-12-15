// mixer.h: turns "how much roll / pitch / yaw push" into per-motor changes.
#pragma once
#include <array>

// Motor order: 0 front_right, 1 rear_left, 2 front_left, 3 rear_right.
// +1 = this motor speeds up for a positive push, -1 = it slows down.
struct MixerTable {
    std::array<double, 4> roll {-1, +1, +1, -1};   // positive roll = right side DOWN
    std::array<double, 4> pitch{+1, -1, +1, -1};   // positive pitch = nose UP
    std::array<double, 4> yaw  {+1, +1, -1, -1};   // positive yaw = nose turns RIGHT
};

// Work the table out from where the motors are (x forward, y right, in metres)
// and which way they spin (+1 = counter-clockwise).
// Stops with an error if a row does not add up to zero.
MixerTable make_mixer(const std::array<double, 4>& x, const std::array<double, 4>& y, const std::array<double, 4>& spin);

struct MixResult {
    std::array<double, 4> u;   // the four motor commands, each between motor_min and 1
    bool limited;              // true if the pushes were too big and had to be cut back
};

// throttle: average motor level (0..1). roll, pitch, yaw: pushes, in the same units
// (a push of 0.05 means +-0.05 on the motors).
MixResult mix(const MixerTable& t, double throttle, double roll, double pitch, double yaw, double motor_min);
