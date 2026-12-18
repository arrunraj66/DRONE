// props.h: movable things the user puts into the simulated world while testing (piece 49): cubes and blocks, cylinders, poles, target pads and
// a rover that is driven by hand. They are for reference (judge a height, a distance), for obstacles (solid ones can be hit) and for targets
// (a pad that moves, a rover to land on). Pure data and maths, no drawing: viewer/props_draw.h draws them, viewer/props_panel.h edits them.
//
// A block is always axis-aligned (its sides face north/east/south/west), because the solid-block test in obstacles.h is. A rover or a mover
// slides along; the drone feels the speed of whatever it touches.
//
// Text format, one per line ('#' starts a comment); north/east in metres, direction in degrees (0 = north, 90 = east):
//   prop  kind solid  north east  a b h  motion reach period direction top_speed
//   kind    box (a north size, b east size, h height) | cyl (a radius, h height) | pole (a radius, h height) | pad (a radius, flat)
//   solid   1 = can be hit, 0 = a picture only
//   motion  still | driven | circle | line
//           circle: goes round (north,east) at radius `reach` m, one lap in `period` s
//           line:   swings back and forth `reach` m either side of (north,east) along `direction`, one swing in `period` s
//           driven: you drive it (numpad 8/5 forward and back, 4/6 turn, or the buttons in the Objects window), top speed `top_speed` m/s
#pragma once
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "obstacles.h"

enum class PropKind { Box, Cyl, Pole, Pad };
enum class PropMotion { Still, Driven, Circle, Line };

struct Prop {
    PropKind kind = PropKind::Box;
    bool solid = true;
    double n = 0, e = 0;                  // where the middle of it is right now (north, east), m
    double a = 1, b = 1, h = 1;           // box: north size, east size, height. Cylinder, pole, pad: a = radius, h = height
    PropMotion motion = PropMotion::Still;
    double cn = 0, ce = 0;                // the middle of its movement (where it stands when still; for a driven one, where it is)
    double reach = 5, period = 20;        // circle: radius, seconds per lap. line: half length, seconds per swing
    double dir = 0;                       // line: direction of the swing; driven: heading. Radians, 0 = north, positive towards east
    double speed_max = 3, speed = 0;      // driven: top speed and the speed it has now, m/s
    double phase = 0;                     // seconds it has been moving
    double vn = 0, ve = 0;                // its velocity now (north, east), m/s

    void place(double north, double east) { cn = n = north;  ce = e = east;  vn = ve = 0; }

    // Move by dt seconds. drive and turn are the hand controls, -1..1 (forward, and right turn); only a driven prop listens to them.
    void update(double dt, double drive, double turn) {
        const double TWO_PI = 6.283185307179586;
        switch (motion) {
        case PropMotion::Still:
            n = cn;  e = ce;  vn = ve = 0;  speed = 0;
            break;
        case PropMotion::Circle: {
            phase += dt;
            const double w = TWO_PI / std::max(0.1, period), ang = w * phase;
            n = cn + reach * std::cos(ang);  e = ce + reach * std::sin(ang);
            vn = -reach * w * std::sin(ang);  ve = reach * w * std::cos(ang);
            break; }
        case PropMotion::Line: {
            phase += dt;
            const double w = TWO_PI / std::max(0.1, period), s = std::sin(w * phase), ds = reach * w * std::cos(w * phase);
            n = cn + reach * s * std::cos(dir);  e = ce + reach * s * std::sin(dir);
            vn = ds * std::cos(dir);  ve = ds * std::sin(dir);
            break; }
        case PropMotion::Driven: {
            const double want = std::max(-1.0, std::min(1.0, drive)) * speed_max, accel = 3.0;      // 3 m/s^2: gets to 3 m/s in a second
            const double step = accel * dt;
            speed += std::max(-step, std::min(step, want - speed));
            dir += std::max(-1.0, std::min(1.0, turn)) * 1.2 * dt;                                  // turns at 1.2 rad/s = 69 degrees a second
            vn = speed * std::cos(dir);  ve = speed * std::sin(dir);
            n += vn * dt;  e += ve * dt;  cn = n;  ce = e;
            break; }
        }
    }
};

inline const char* prop_kind_name(PropKind k) { return k == PropKind::Box ? "box" : k == PropKind::Cyl ? "cyl" : k == PropKind::Pole ? "pole" : "pad"; }
inline const char* prop_motion_name(PropMotion m) { return m == PropMotion::Still ? "still" : m == PropMotion::Driven ? "driven" : m == PropMotion::Circle ? "circle" : "line"; }

// The solid props become blocks and cylinders for the simulator, with the speed they are moving at. `out` already holds the town.
inline void props_to_obstacles(const std::vector<Prop>& ps, Obstacles& out) {
    for (const Prop& p : ps) {
        if (!p.solid || p.kind == PropKind::Pad) continue;
        const Vec3 v{p.vn, p.ve, 0};
        if (p.kind == PropKind::Box) { Box b{p.n - p.a / 2, p.n + p.a / 2, p.e - p.b / 2, p.e + p.b / 2, p.h};  b.vel = v;  out.boxes.push_back(b); }
        else { Cyl c{p.n, p.e, p.a, p.h};  c.vel = v;  out.cyls.push_back(c); }
    }
}

inline std::string props_to_text(const std::vector<Prop>& ps) {
    std::ostringstream o;
    o << "# props.cfg: the movable things (piece 49). prop kind solid north east a b h motion reach period direction_deg top_speed\n";
    for (const Prop& p : ps) {
        o << "prop " << prop_kind_name(p.kind) << ' ' << (p.solid ? 1 : 0) << ' ' << p.cn << ' ' << p.ce << ' ' << p.a << ' ' << p.b << ' ' << p.h << ' '
          << prop_motion_name(p.motion) << ' ' << p.reach << ' ' << p.period << ' ' << p.dir * 180.0 / 3.14159265358979 << ' ' << p.speed_max << '\n';
    }
    return o.str();
}

inline std::vector<Prop> props_from_text(const std::string& text) {
    std::vector<Prop> out;
    std::istringstream in(text);
    std::string line;
    int no = 0;
    while (std::getline(in, line)) {
        ++no;
        const size_t hash = line.find('#');
        if (hash != std::string::npos) line.resize(hash);
        std::istringstream ls(line);
        std::string word, kind, motion;
        if (!(ls >> word)) continue;
        auto fail = [&](const std::string& what) { throw std::runtime_error("props file line " + std::to_string(no) + ": " + what); };
        if (word != "prop") fail("unknown word \"" + word + "\"");
        Prop p;
        int solid = 1;  double dir_deg = 0;
        if (!(ls >> kind >> solid >> p.cn >> p.ce >> p.a >> p.b >> p.h >> motion >> p.reach >> p.period >> dir_deg >> p.speed_max)) fail("expected: kind solid north east a b h motion reach period direction top_speed");
        if (kind == "box") p.kind = PropKind::Box;  else if (kind == "cyl") p.kind = PropKind::Cyl;  else if (kind == "pole") p.kind = PropKind::Pole;  else if (kind == "pad") p.kind = PropKind::Pad;
        else fail("kind must be box, cyl, pole or pad, not \"" + kind + "\"");
        if (motion == "still") p.motion = PropMotion::Still;  else if (motion == "driven") p.motion = PropMotion::Driven;
        else if (motion == "circle") p.motion = PropMotion::Circle;  else if (motion == "line") p.motion = PropMotion::Line;
        else fail("motion must be still, driven, circle or line, not \"" + motion + "\"");
        if (p.a <= 0 || p.b <= 0 || p.h <= 0 || p.period <= 0 || p.reach < 0 || p.speed_max < 0) fail("sizes and the period must be above 0");
        p.solid = solid != 0;  p.dir = dir_deg * 3.14159265358979 / 180.0;
        p.n = p.cn;  p.e = p.ce;
        out.push_back(p);
    }
    return out;
}

// Returns false if the file does not exist (that is fine: no props yet). A file with a mistake throws, naming the line.
inline bool props_load(const std::string& path, std::vector<Prop>* out) {
    std::ifstream f(path);
    if (!f) return false;
    std::stringstream ss;  ss << f.rdbuf();
    *out = props_from_text(ss.str());
    return true;
}
inline bool props_save(const std::string& path, const std::vector<Prop>& ps) {
    std::ofstream f(path);
    if (!f) return false;
    f << props_to_text(ps);
    return bool(f);
}
