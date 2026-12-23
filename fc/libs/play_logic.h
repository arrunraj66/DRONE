// play_logic.h: the parts of the PLAY, EYES and scene tools that need no screen: gate course timing, gamepad sticks, flight recorder, undo.
#pragma once
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
#include "quat.h"
#include "vec3.h"

namespace play {

struct Gate { double n, e, height, heading_deg; };          // centre; heading = the way you fly through it (0 = north)
constexpr double GATE_HALF = 1.5;                           // half the width and half the height of the opening, m

// did the straight step from a to b (NED) go through the opening, in either direction?
inline bool through(const Gate& g, Vec3 a, Vec3 b) {
    const double c = std::cos(g.heading_deg * 3.14159265358979 / 180), s = std::sin(g.heading_deg * 3.14159265358979 / 180);
    const double da = (a.x - g.n) * c + (a.y - g.e) * s, db = (b.x - g.n) * c + (b.y - g.e) * s;
    if (da == db || (da < 0) == (db < 0)) return false;
    const double k = da / (da - db);
    const Vec3 p = a + (b - a) * k;
    const double side = -(p.x - g.n) * s + (p.y - g.e) * c;
    return std::fabs(side) <= GATE_HALF && std::fabs(-p.z - g.height) <= GATE_HALF;
}

struct Course {
    std::vector<Gate> gates{{8, 0, 3, 0}, {18, 8, 4, 90}, {10, 18, 3, 180}, {-2, 14, 5, 225}, {-6, 2, 3, 270}};
    int next = 0;                 // the gate to fly through now
    bool running = false;
    double start_s = 0, last_lap_s = -1, best_lap_s = -1;
    int laps = 0;
    Vec3 prev{};  bool have_prev = false;
    void reset() { next = 0;  running = false;  have_prev = false;  last_lap_s = -1;  laps = 0; }
    // the clock starts at gate 1 and a lap ends when you come through gate 1 again after all the others
    bool step(Vec3 pos, double t) {
        bool passed = false;
        if (have_prev && !gates.empty() && through(gates[(size_t)next], prev, pos)) {
            passed = true;
            if (next == 0) {
                if (running) { last_lap_s = t - start_s;  ++laps;  if (best_lap_s < 0 || last_lap_s < best_lap_s) best_lap_s = last_lap_s; }
                running = true;  start_s = t;
            }
            next = (next + 1) % (int)gates.size();
        }
        prev = pos;  have_prev = true;
        return passed;
    }
};

// gamepad sticks (-1..1, down and right positive, as the joystick reports them) to what we ask the drone for
inline double dead(double v) { const double a = std::fabs(v);  return a < 0.10 ? 0 : (v < 0 ? -1 : 1) * std::min(1.0, (a - 0.10) / 0.90); }
struct Ask { double roll = 0, pitch = 0, yaw_rate = 0, throttle = 0; };
// Some devices that are not gamepads still look like one to Linux, with a "stick" stuck at full. So a gamepad
// counts only after the user switched it on AND all four stick axes have been seen in the middle.
struct PadGate {
    bool use = false, ready = false;
    bool allow(double lx, double ly, double rx, double ry) {
        if (!use) { ready = false;  return false; }
        if (dead(lx) == 0 && dead(ly) == 0 && dead(rx) == 0 && dead(ry) == 0) ready = true;
        return ready;
    }
};
inline Ask sticks(double left_x, double left_y, double right_x, double right_y, double max_tilt, double max_yaw_rate) {
    return {dead(right_x) * max_tilt, dead(right_y) * max_tilt, dead(left_x) * max_yaw_rate, -dead(left_y) * 0.08};
}

struct Frame { float t;  Vec3 pos;  Quat q;  float w[4]; };
struct Recorder {
    std::vector<Frame> f;
    double last = -1;
    static constexpr size_t MAX = 30000;                    // 10 minutes at 50 per second
    void add(double t, Vec3 pos, Quat q, const double* w) {
        if (t < last) { f.clear();  last = -1; }            // the flight was restarted
        if (last >= 0 && t - last < 0.02 - 1e-9) return;
        last = t;
        if (f.size() >= MAX) f.erase(f.begin(), f.begin() + 500);
        f.push_back({(float)t, pos, q, {(float)w[0], (float)w[1], (float)w[2], (float)w[3]}});
    }
    double from() const { return f.empty() ? 0 : f.front().t; }
    double to() const { return f.empty() ? 0 : f.back().t; }
    const Frame* at(double t) const {
        if (f.empty()) return nullptr;
        auto it = std::lower_bound(f.begin(), f.end(), t, [](const Frame& a, double v) { return a.t < v; });
        return it == f.end() ? &f.back() : &*it;
    }
};

// undo and redo of a text (the world file)
struct History {
    std::vector<std::string> back, forth;
    std::string now;
    bool started = false;
    void see(const std::string& s) {                        // call with the current text whenever nothing is being dragged
        if (!started) { now = s;  started = true;  return; }
        if (s == now) return;
        back.push_back(now);  if (back.size() > 100) back.erase(back.begin());
        now = s;  forth.clear();
    }
    bool undo() { if (back.empty()) return false;  forth.push_back(now);  now = back.back();  back.pop_back();  return true; }
    bool redo() { if (forth.empty()) return false;  back.push_back(now);  now = forth.back();  forth.pop_back();  return true; }
};
}  // namespace play
