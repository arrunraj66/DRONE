// calib.h: the arithmetic of sensor calibration. Raw readings go in, the corrections come out.
// Body axes: x forward, y right, z down. An accelerometer at rest reads +9.81 along whatever points UP.
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include "vec3.h"

namespace calib {
constexpr double G = 9.80665;

struct Average {                                  // the mean of some readings, and how much they moved
    Vec3 sum{0, 0, 0}, lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};  int n = 0;
    void add(Vec3 v) {
        sum = sum + v;  ++n;
        lo = {std::min(lo.x, v.x), std::min(lo.y, v.y), std::min(lo.z, v.z)};
        hi = {std::max(hi.x, v.x), std::max(hi.y, v.y), std::max(hi.z, v.z)};
    }
    Vec3 mean() const { return n ? sum * (1.0 / n) : Vec3{0, 0, 0}; }
    double spread() const { return n ? std::max({hi.x - lo.x, hi.y - lo.y, hi.z - lo.z}) : 0; }
};

// ---- gyro: still on the table, so whatever it reads is its error (rad/s) ----
inline const char* gyro_check(const Average& a) {             // nullptr = good
    if (a.n < 10) return "not enough readings: is the drone connected?";
    if (a.spread() > 0.06) return "it moved: keep it still and try again";
    const Vec3 m = a.mean();
    if (std::max({std::fabs(m.x), std::fabs(m.y), std::fabs(m.z)}) > 0.2) return "it reads too much to be an offset: was it turning?";
    return nullptr;
}

// ---- accelerometer: rest on each of the six sides; each axis then reads +1 g once and -1 g once ----
enum Side { LEVEL, ON_BACK, NOSE_DOWN, NOSE_UP, LEFT_DOWN, RIGHT_DOWN, SIDES };
struct SideInfo { const char* name;  double roll_deg, pitch_deg;  int axis;  double sign; };
inline const SideInfo& side(int i) {
    static const SideInfo s[SIDES] = {
        {"level, the right way up", 0, 0, 2, -1}, {"on its back, upside down", 180, 0, 2, 1}, {"nose pointing down", 0, -90, 0, -1},
        {"nose pointing up", 0, 90, 0, 1},        {"left side down", -90, 0, 1, 1},          {"right side down", 90, 0, 1, -1}};
    return s[i];
}
inline double axis_of(Vec3 v, int a) { return a == 0 ? v.x : a == 1 ? v.y : v.z; }
inline const char* side_check(int i, const Average& a) {
    if (a.n < 5) return "not enough readings: is the drone connected?";
    if (a.spread() > 1.0) return "it moved: hold it still and try again";
    if (axis_of(a.mean(), side(i).axis) * side(i).sign < 0.8 * G) return "that is not this side: turn it as described";
    return nullptr;
}
struct Accel { Vec3 offset{0, 0, 0}, scale{1, 1, 1};  bool ok = false; };
// corrected = (raw - offset) * scale
inline Accel solve_accel(const Vec3 (&mean)[SIDES]) {
    double hi[3] = {0, 0, 0}, lo[3] = {0, 0, 0};
    for (int i = 0; i < SIDES; ++i) { const SideInfo& s = side(i);  (s.sign > 0 ? hi : lo)[s.axis] = axis_of(mean[i], s.axis); }
    Accel r;  double off[3], sc[3];
    for (int a = 0; a < 3; ++a) {
        if (hi[a] - lo[a] < 1.5 * G) return r;
        off[a] = 0.5 * (hi[a] + lo[a]);  sc[a] = 2 * G / (hi[a] - lo[a]);
        if (std::fabs(off[a]) > 3 || sc[a] < 0.8 || sc[a] > 1.2) return r;       // a broken chip, not a calibration
    }
    r.offset = {off[0], off[1], off[2]};  r.scale = {sc[0], sc[1], sc[2]};  r.ok = true;
    return r;
}

// ---- compass: turned every way, the readings lie on a ball. Its centre is the offset (microtesla) ----
struct Sphere { Vec3 centre{0, 0, 0};  double radius = 0, error = 0;  bool ok = false;  const char* why = "not enough readings"; };
inline Sphere fit_sphere(const std::vector<Vec3>& p) {
    Sphere r;
    if (p.size() < 30) return r;
    // |p|^2 = 2 c . p + (radius^2 - |c|^2): four unknowns, solved by least squares
    double A[4][5] = {};
    for (const Vec3& v : p) {
        const double row[4] = {2 * v.x, 2 * v.y, 2 * v.z, 1}, rhs = v.x * v.x + v.y * v.y + v.z * v.z;
        for (int i = 0; i < 4; ++i) { for (int j = 0; j < 4; ++j) A[i][j] += row[i] * row[j];  A[i][4] += row[i] * rhs; }
    }
    for (int c = 0; c < 4; ++c) {                                    // Gaussian elimination, largest pivot first
        int best = c;  for (int i = c + 1; i < 4; ++i) if (std::fabs(A[i][c]) > std::fabs(A[best][c])) best = i;
        if (std::fabs(A[best][c]) < 1e-6) { r.why = "turn it more: the readings are all in one plane";  return r; }
        for (int j = 0; j < 5; ++j) std::swap(A[c][j], A[best][j]);
        for (int i = 0; i < 4; ++i) if (i != c) { const double k = A[i][c] / A[c][c];  for (int j = c; j < 5; ++j) A[i][j] -= k * A[c][j]; }
    }
    double x[4];  for (int i = 0; i < 4; ++i) x[i] = A[i][4] / A[i][i];
    r.centre = {x[0], x[1], x[2]};
    const double r2 = x[3] + x[0] * x[0] + x[1] * x[1] + x[2] * x[2];
    if (r2 <= 0) { r.why = "the readings make no ball";  return r; }
    r.radius = std::sqrt(r2);
    Vec3 lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};  double sum = 0;
    for (const Vec3& v : p) {
        const double d = norm(v - r.centre) - r.radius;  sum += d * d;
        lo = {std::min(lo.x, v.x), std::min(lo.y, v.y), std::min(lo.z, v.z)};  hi = {std::max(hi.x, v.x), std::max(hi.y, v.y), std::max(hi.z, v.z)};
    }
    r.error = std::sqrt(sum / (double)p.size());
    if (std::min({hi.x - lo.x, hi.y - lo.y, hi.z - lo.z}) < 1.2 * r.radius) { r.why = "turn it more: some directions were never pointed north";  return r; }
    if (r.radius < 20 || r.radius > 80) { r.why = "the strength is not the earth's field (25 to 65 microtesla)";  return r; }
    if (r.error > 0.08 * r.radius) { r.why = "too rough: move away from metal and magnets";  return r; }
    r.ok = true;  r.why = "";
    return r;
}
}  // namespace calib
