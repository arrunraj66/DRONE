// arm_lab.h: the parts lab (piece L3): how heavy, how stiff and how shaky an arm is, for any material and shape. Plain textbook beam formulas
// for a beam held at one end with the motor at the other. No graphics, no files. An estimate: real arms also twist and the joints give a little.
#pragma once
#include <algorithm>
#include <cmath>

namespace lab {
constexpr double PI = 3.14159265358979323846;
enum Shape { ROUND = 0, SQUARE = 1, PLATE = 2 };
inline const char* const SHAPE_NAMES[] = {"round tube", "square tube", "flat plate"};

struct Arm {
    int shape = ROUND;
    double outer_mm = 16;      // tube: outside diameter or side. plate: width
    double wall_mm = 1;        // tube: wall. plate: thickness
    double length_m = 0.25;    // centre to motor
};
struct Material { double density = -1, E_gpa = -1, strength_mpa = -1; };      // -1 = not known

struct Result {
    double area_mm2 = 0, I_mm4 = 0;              // cross-section; I is for bending up and down
    double mass_g = -1;                          // one arm
    double bend_mm = -1, stress_mpa = -1, safety = -1;
    double natural_hz = -1;                      // how fast the arm shakes by itself with the motor on the end
};

inline Result arm(const Arm& a, const Material& m, double force_n, double motor_unit_g) {
    Result r;
    const double o = a.outer_mm, w = std::min(a.wall_mm, a.shape == PLATE ? a.wall_mm : o / 2);
    double c_mm = o / 2;                          // distance from the middle to the outer fibre
    if (a.shape == ROUND) { const double i = o - 2 * w;  r.area_mm2 = PI / 4 * (o * o - i * i);  r.I_mm4 = PI / 64 * (std::pow(o, 4) - std::pow(i, 4)); }
    else if (a.shape == SQUARE) { const double i = o - 2 * w;  r.area_mm2 = o * o - i * i;  r.I_mm4 = (std::pow(o, 4) - std::pow(i, 4)) / 12; }
    else { r.area_mm2 = o * w;  r.I_mm4 = o * w * w * w / 12;  c_mm = w / 2; }
    if (r.area_mm2 <= 0 || r.I_mm4 <= 0 || a.length_m <= 0) return r;
    const double L = a.length_m, I = r.I_mm4 * 1e-12, moment = force_n * L;
    if (m.density > 0) r.mass_g = m.density * r.area_mm2 * 1e-6 * L * 1000;
    r.stress_mpa = moment * (c_mm / 1000) / I / 1e6;
    if (m.strength_mpa > 0 && r.stress_mpa > 0) r.safety = m.strength_mpa / r.stress_mpa;
    if (m.E_gpa > 0) {
        const double k = 3 * m.E_gpa * 1e9 * I / (L * L * L);                      // stiffness at the tip, N/m
        r.bend_mm = force_n / k * 1000;
        if (r.mass_g >= 0 && motor_unit_g > 0) r.natural_hz = std::sqrt(k / ((motor_unit_g + 0.2357 * r.mass_g) / 1000)) / (2 * PI);
    }
    return r;
}

// rough frame mass: four arms, a top and a bottom plate (each about a square of 0.7 x the arm length), and the rest (screws, standoffs, legs, wires)
inline double frame_mass_g(const Arm& a, const Material& m, double plate_mm, double rest_g) {
    const Result r = arm(a, m, 0, 0);
    if (r.mass_g < 0) return -1;
    const double side = 0.7 * a.length_m;
    return 4 * r.mass_g + 2 * m.density * side * side * (plate_mm / 1000) * 1000 + rest_g;
}

// the motors turn hover_rps times a second in a hover; a two-blade propeller also pushes twice per turn (blades_hz = blades x hover_rps)
enum Shake { UNKNOWN, FINE, AT_HOVER, BELOW_HOVER };
inline Shake shake(double natural_hz, double hover_rps, double blades) {
    if (natural_hz <= 0 || hover_rps <= 0) return UNKNOWN;
    auto close = [&](double f) { return f > 0.8 * natural_hz && f < 1.2 * natural_hz; };
    if (close(hover_rps) || close(hover_rps * blades)) return AT_HOVER;
    return natural_hz < hover_rps ? BELOW_HOVER : FINE;
}
}  // namespace lab
