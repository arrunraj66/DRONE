// frame.h: from two things you can measure with a ruler and a scale (arm length, weight) to the numbers the simulator needs
// (where the four motors sit, and how hard the body is to turn). Plain numbers in, plain numbers out: no files, no graphics.
//
// The drone is modelled as two pieces:
//   * four "motor units" (motor + propeller + its arm), each a small point of mass sitting at a motor position;
//   * the middle (frame plates, battery, flight controller): a solid round block (a short cylinder) at the centre.
// Turning inertia of a body is "mass x distance squared" added up over all its pieces: far-away mass is hard to turn.
// This is an ESTIMATE. A real drone's inertia is best measured (swing it on a string); type that measured number into vehicle.cfg when you have it.
#pragma once
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

namespace frame {

struct Spec {
    double arm_m          = 0.245;    // distance from the centre of the drone to each motor, metres (the PX4 X500 is 0.245)
    double mass_kg        = 1.248;    // the whole drone, ready to fly
    double motor_unit_kg  = 0.100;    // one motor + propeller + its arm
    double body_radius_m  = 0.08;     // the middle block: how wide it is (radius)
    double body_height_m  = 0.08;     // ...and how tall
};

struct Layout {
    double x[4], y[4], spin[4];       // same motor order as the shipped vehicle.cfg: 0 front_right, 1 rear_left, 2 front_left, 3 rear_right
    double ixx, iyy, izz;             // kg m^2
};

// The usual X frame: the motors sit on the corners of a square, each arm_m from the centre.
inline Layout build_x(const Spec& s) {
    if (!(s.arm_m >= 0.03 && s.arm_m <= 2.0)) throw std::runtime_error("arm length must be between 0.03 m and 2 m (it is the distance centre to motor, in metres)");
    if (!(s.mass_kg > 0)) throw std::runtime_error("weight must be above 0 (kilograms)");
    if (!(s.motor_unit_kg > 0 && s.body_radius_m > 0 && s.body_height_m > 0)) throw std::runtime_error("motor weight, body radius and body height must be above 0");
    const double m_mid = s.mass_kg - 4 * s.motor_unit_kg;
    if (!(m_mid >= 0.05)) throw std::runtime_error("the drone is too light for four motor units of " + std::to_string(s.motor_unit_kg) + " kg: less than 50 g is left for the middle (raise the weight or lower the motor weight)");
    const double d = s.arm_m / std::sqrt(2.0);                     // each of x and y: the corner of a square whose half-diagonal is arm_m
    Layout L;
    const double sx[4] = {+1, -1, +1, -1}, sy[4] = {+1, -1, -1, +1}, sp[4] = {+1, +1, -1, -1};
    for (int i = 0; i < 4; ++i) { L.x[i] = sx[i] * d;  L.y[i] = sy[i] * d;  L.spin[i] = sp[i]; }
    const double r2 = s.body_radius_m * s.body_radius_m, h2 = s.body_height_m * s.body_height_m;
    const double mid_xy = m_mid * (3 * r2 + h2) / 12.0;              // solid cylinder, turning about a line through its middle, sideways
    const double mid_z  = m_mid * r2 / 2.0;                          // ...and about its own axis
    L.ixx = mid_xy + 4 * s.motor_unit_kg * d * d;                    // four points at distance d from the x line (their y), added up
    L.iyy = mid_xy + 4 * s.motor_unit_kg * d * d;
    L.izz = mid_z  + 4 * s.motor_unit_kg * (2 * d * d);              // about the vertical line each point is arm_m away: d*d + d*d
    return L;
}

// ---- writing the numbers into the lines of a vehicle.cfg ----
// Finds the line "key = old   # comment" and swaps only the value; the key, its alignment and the comment stay as they were.
// A key that is missing is an error (this never adds lines, so it can never create a duplicate).
inline void set_value(std::vector<std::string>& lines, const std::string& key, const std::string& value) {
    for (auto& l : lines) {
        const auto a = l.find_first_not_of(" \t");
        if (a == std::string::npos || l[a] == '#') continue;
        const auto eq = l.find('=');
        if (eq == std::string::npos) continue;
        auto b = l.find_last_not_of(" \t", eq - 1);
        if (b == std::string::npos || l.substr(a, b - a + 1) != key) continue;
        const auto hash = l.find('#', eq);
        l = l.substr(0, eq + 1) + " " + value + (hash == std::string::npos ? "" : "   " + l.substr(hash));
        return;
    }
    throw std::runtime_error("the file has no line for " + key);
}
inline std::string fmt(const char* f, double v) { char b[40];  std::snprintf(b, sizeof b, f, v);  return b; }

// Puts weight, motor positions and the three inertias into the lines. Motor spins are not touched (they are part of the frame type).
inline void apply(std::vector<std::string>& lines, const Layout& L, double mass_kg) {
    set_value(lines, "body.mass_kg", fmt("%.5g", mass_kg));
    set_value(lines, "body.inertia_x_kgm2", fmt("%.6g", L.ixx));
    set_value(lines, "body.inertia_y_kgm2", fmt("%.6g", L.iyy));
    set_value(lines, "body.inertia_z_kgm2", fmt("%.6g", L.izz));
    for (int i = 0; i < 4; ++i) {
        set_value(lines, "motor" + std::to_string(i) + ".x_m", fmt("%.5f", L.x[i]));
        set_value(lines, "motor" + std::to_string(i) + ".y_m", fmt("%.5f", L.y[i]));
    }
}

}  // namespace frame
