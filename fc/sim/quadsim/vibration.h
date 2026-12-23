// vibration.h: what an out-of-balance motor or propeller adds to the IMU readings (piece L3b). A spinning weight that is off centre pulls
// outwards with force = unbalance x speed^2, and the pull goes round with the motor. If that beat is near the arm's own rhythm the arm
// makes it bigger. A simple model: no harmonics, no soft mounting of the flight controller, the shaking does not move the drone itself.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "quadsim.h"

struct VibParams {
    double unbalance_gmm = 0;        // off-centre weight x its distance from the shaft, in gram millimetres. 0 = no vibration
    double arm_hz = 0;               // the arm's own rhythm. 0 = not known: the arm neither grows nor shrinks the shaking
    double zeta = 0.05;              // how quickly the arm stops ringing (0.05 = little damping)
};

// how much the arm multiplies a beat of f_hz (one mass on a spring)
inline double arm_gain(double f_hz, double arm_hz, double zeta) {
    if (arm_hz <= 0 || f_hz <= 0) return 1;
    const double r = f_hz / arm_hz, a = 1 - r * r, b = 2 * zeta * r;
    return 1 / std::max(1e-6, std::sqrt(a * a + b * b));
}

class Vibration {
public:
    // move the motors on by dt and give what the shaking adds, in body axes (m/s^2 and rad/s)
    void add(const VibParams& v, const QuadParams& p, const std::array<double, 4>& motor_w, double dt, Vec3& accel, Vec3& gyro) {
        if (v.unbalance_gmm <= 0 || p.mass <= 0) return;
        const double U = v.unbalance_gmm * 1e-6;                          // kg m
        Vec3 sa{}, sg{};                                                  // the raw shaking of this instant
        for (int i = 0; i < 4; ++i) {
            const double w = motor_w[i];
            phase_[i] = std::fmod(phase_[i] + p.spin[i] * w * dt, 2 * 3.14159265358979323846);
            if (w < 1) continue;                                          // standing still
            const double F = U * w * w, c = std::cos(phase_[i]), s = std::sin(phase_[i]);
            const double g = arm_gain(w / (2 * 3.14159265358979323846), v.arm_hz, v.zeta);
            const Vec3 arm{p.x[i], p.y[i], 0};
            sa = sa + Vec3{F * c, F * s, F * s * g} * (1 / p.mass);         // the arm bends up and down, so only that part grows
            // the same pull twists the drone about its middle. A twist that beats w times a second turns it by (twist's integral) / inertia
            if (p.inertia.x > 0 && p.inertia.y > 0 && p.inertia.z > 0) {
                const Vec3 amp = cross(arm, Vec3{F * s, -F * c, -F * c * g}) * (p.spin[i] / w);
                sg = sg + Vec3{amp.x / p.inertia.x, amp.y / p.inertia.y, amp.z / p.inertia.z};
            }
        }
        // Keep only the fast part (above about 10 Hz). The true motion of the drone does not include this shaking, so a slow leftover
        // (made when the flight code changes motor speed in step with the shaking) would be a turn that never happened.
        const double k = dt / (dt + 1 / (2 * 3.14159265358979323846 * 10));
        mean_a_ = mean_a_ + (sa - mean_a_) * k;
        mean_g_ = mean_g_ + (sg - mean_g_) * k;
        accel = accel + sa - mean_a_;
        gyro = gyro + sg - mean_g_;
    }
private:
    Vec3 mean_a_{}, mean_g_{};
    std::array<double, 4> phase_{0.0, 1.7, 3.6, 5.1};                      // each motor's heavy spot starts somewhere else
};
