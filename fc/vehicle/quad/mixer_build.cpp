// mixer_build.cpp: work the mixer table out from the motor positions (piece 45).
// Setup code for the computer: it can refuse (throw) when the numbers make no sense. The board does not run this;
// it is given the finished table as constants. Every other flight source is compiled without exceptions.
#include "mixer.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

MixerTable make_mixer(const std::array<double, 4>& x, const std::array<double, 4>& y, const std::array<double, 4>& spin) {
    // The farthest motor from the centre sets the scale, so the biggest table entry is 1.
    double xh = 0, yh = 0;
    for (int i = 0; i < 4; ++i) {
        xh = std::max(xh, std::fabs(x[i]));
        yh = std::max(yh, std::fabs(y[i]));
    }
    if (xh <= 0 || yh <= 0) throw std::runtime_error("mixer: motor positions are all zero");

    MixerTable t;
    double sum_roll = 0, sum_pitch = 0, sum_yaw = 0;
    for (int i = 0; i < 4; ++i) {
        t.roll[i]  = -y[i] / yh;    // right-side motors (y > 0) slow down for a positive roll push
        t.pitch[i] =  x[i] / xh;    // front motors (x > 0) speed up for a positive pitch push
        t.yaw[i]   =  spin[i];      // counter-clockwise motors speed up for a positive yaw push
        sum_roll += t.roll[i];  sum_pitch += t.pitch[i];  sum_yaw += t.yaw[i];
    }
    // A push must never change the total thrust, so every row has to add up to zero.
    if (std::fabs(sum_roll) > 1e-9 || std::fabs(sum_pitch) > 1e-9 || std::fabs(sum_yaw) > 1e-9)
        throw std::runtime_error("mixer: a row does not add up to zero");
    return t;
}
