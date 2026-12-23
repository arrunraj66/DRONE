// world_edit.h: changing a World by hand (piece 53): write it back to text, pick the thing under a point, add, move, resize and delete.
// The viewer's EDITOR tab uses it; it knows nothing about the screen. Positions are north/east metres on the ground (NED), like world.cfg.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include "world.h"

enum class WKind { None, Building, Pillar, Tree, Wind, NoFly, Pad };

struct WHit {                                  // one thing in the world: its kind and its place in that kind's list
    WKind kind = WKind::None;
    int idx = -1;
    bool ok() const { return kind != WKind::None && idx >= 0; }
};

inline const char* wkind_name(WKind k) {
    switch (k) {
        case WKind::Building: return "building";   case WKind::Pillar: return "pillar";   case WKind::Tree: return "tree";
        case WKind::Wind: return "wind column";    case WKind::NoFly: return "no-fly circle";   case WKind::Pad: return "landing pad";
        default: return "nothing";
    }
}

// the numbers the properties panel edits: centre n,e; a, b = sizes; h = height. building: a = length north, b = width east. round things: a = radius.
struct WProps { double n = 0, e = 0, a = 0, b = 0, h = 0; };

inline bool world_get(const World& w, WHit t, WProps* p) {
    if (!t.ok()) return false;
    const size_t i = (size_t)t.idx;
    switch (t.kind) {
        case WKind::Building: if (i >= w.solid.boxes.size()) return false;
            { const Box& b = w.solid.boxes[i];  *p = {(b.n0 + b.n1) / 2, (b.e0 + b.e1) / 2, b.n1 - b.n0, b.e1 - b.e0, b.h}; } return true;
        case WKind::Pillar: case WKind::Tree: if (i >= w.solid.cyls.size()) return false;
            { const Cyl& c = w.solid.cyls[i];  *p = {c.n, c.e, c.r, 0, c.h}; } return true;
        case WKind::Wind: if (i >= w.solid.zones.size()) return false;
            { const WindZone& z = w.solid.zones[i];  *p = {z.n, z.e, z.r, 0, z.h}; } return true;
        case WKind::NoFly: if (i >= w.nofly.size()) return false;   *p = {w.nofly[i].n, w.nofly[i].e, w.nofly[i].r, 0, 0};  return true;
        case WKind::Pad: if (i >= w.pads.size()) return false;      *p = {w.pads[i].n, w.pads[i].e, w.pads[i].r, 0, 0};  return true;
        default: return false;
    }
}

// sizes are kept above a small minimum so nothing can become flat or inside out
inline bool world_set(World& w, WHit t, WProps p) {
    if (!t.ok()) return false;
    const double lo = 0.2;
    const size_t i = (size_t)t.idx;
    switch (t.kind) {
        case WKind::Building: if (i >= w.solid.boxes.size()) return false;
            { Box& b = w.solid.boxes[i];  const double a = std::max(p.a, lo), c = std::max(p.b, lo);
              b.n0 = p.n - a / 2;  b.n1 = p.n + a / 2;  b.e0 = p.e - c / 2;  b.e1 = p.e + c / 2;  b.h = std::max(p.h, lo); } return true;
        case WKind::Pillar: case WKind::Tree: if (i >= w.solid.cyls.size()) return false;
            { Cyl& c = w.solid.cyls[i];  c.n = p.n;  c.e = p.e;  c.r = std::max(p.a, 0.05);  c.h = std::max(p.h, lo); } return true;
        case WKind::Wind: if (i >= w.solid.zones.size()) return false;
            { WindZone& z = w.solid.zones[i];  z.n = p.n;  z.e = p.e;  z.r = std::max(p.a, lo);  z.h = std::max(p.h, lo); } return true;
        case WKind::NoFly: if (i >= w.nofly.size()) return false;   w.nofly[i] = {p.n, p.e, std::max(p.a, lo)};  return true;
        case WKind::Pad: if (i >= w.pads.size()) return false;      w.pads[i] = {p.n, p.e, std::max(p.a, lo)};  return true;
        default: return false;
    }
}

inline bool world_move(World& w, WHit t, double n, double e) {          // the same thing, with the same size, somewhere else
    WProps p;
    if (!world_get(w, t, &p)) return false;
    p.n = n;  p.e = e;
    return world_set(w, t, p);
}

inline WHit world_add(World& w, WKind k, double n, double e) {          // a new thing of a usual size, centred at (n, e)
    WHit t;  t.kind = k;
    switch (k) {
        case WKind::Building: w.solid.boxes.push_back({n - 4, n + 4, e - 4, e + 4, 8});  t.idx = (int)w.solid.boxes.size() - 1;  break;
        case WKind::Pillar: case WKind::Tree: { Cyl c{n, e, k == WKind::Tree ? 0.35 : 0.5, k == WKind::Tree ? 5.0 : 6.0};  c.tree = k == WKind::Tree;
            w.solid.cyls.push_back(c);  t.idx = (int)w.solid.cyls.size() - 1; } break;
        case WKind::Wind: w.solid.zones.push_back({n, e, 5, 12, Vec3{0, 6, 0}});  t.idx = (int)w.solid.zones.size() - 1;  break;
        case WKind::NoFly: w.nofly.push_back({n, e, 8});  t.idx = (int)w.nofly.size() - 1;  break;
        case WKind::Pad: w.pads.push_back({n, e, 1.5});  t.idx = (int)w.pads.size() - 1;  break;
        default: return WHit{};
    }
    return t;
}

inline bool world_delete(World& w, WHit t) {
    if (!t.ok()) return false;
    const size_t i = (size_t)t.idx;
    switch (t.kind) {
        case WKind::Building: if (i >= w.solid.boxes.size()) return false;   w.solid.boxes.erase(w.solid.boxes.begin() + (long)i);  return true;
        case WKind::Pillar: case WKind::Tree: if (i >= w.solid.cyls.size()) return false;   w.solid.cyls.erase(w.solid.cyls.begin() + (long)i);  return true;
        case WKind::Wind: if (i >= w.solid.zones.size()) return false;       w.solid.zones.erase(w.solid.zones.begin() + (long)i);  return true;
        case WKind::NoFly: if (i >= w.nofly.size()) return false;            w.nofly.erase(w.nofly.begin() + (long)i);  return true;
        case WKind::Pad: if (i >= w.pads.size()) return false;               w.pads.erase(w.pads.begin() + (long)i);  return true;
        default: return false;
    }
}

// What is under the point (n, e)? Small solid things first (so a tree in a wind column can be picked), then buildings, pads, wind columns,
// and the big no-fly circles last. `slack` is extra reach in metres so thin things (a trunk) can still be hit with a mouse. Later items win.
inline WHit world_pick(const World& w, double n, double e, double slack = 0.4) {
    for (int i = (int)w.solid.cyls.size() - 1; i >= 0; --i) {
        const Cyl& c = w.solid.cyls[(size_t)i];
        if (!c.hidden && std::hypot(n - c.n, e - c.e) <= c.r + slack) return {c.tree ? WKind::Tree : WKind::Pillar, i};
    }
    for (int i = (int)w.solid.boxes.size() - 1; i >= 0; --i) {
        const Box& b = w.solid.boxes[(size_t)i];
        if (!b.hidden && n >= b.n0 - slack && n <= b.n1 + slack && e >= b.e0 - slack && e <= b.e1 + slack) return {WKind::Building, i};
    }
    for (int i = (int)w.pads.size() - 1; i >= 0; --i)
        if (std::hypot(n - w.pads[(size_t)i].n, e - w.pads[(size_t)i].e) <= w.pads[(size_t)i].r + slack) return {WKind::Pad, i};
    for (int i = (int)w.solid.zones.size() - 1; i >= 0; --i)
        if (std::hypot(n - w.solid.zones[(size_t)i].n, e - w.solid.zones[(size_t)i].e) <= w.solid.zones[(size_t)i].r) return {WKind::Wind, i};
    for (int i = (int)w.nofly.size() - 1; i >= 0; --i)
        if (std::hypot(n - w.nofly[(size_t)i].n, e - w.nofly[(size_t)i].e) <= w.nofly[(size_t)i].r) return {WKind::NoFly, i};
    return WHit{};
}

inline double snap_to(double v, double step) { return step > 0 ? std::round(v / step) * step : v; }

// the world as the text of a world file (what World::parse reads back)
inline std::string world_to_text(const World& w) {
    std::string s = "# world file written by the viewer's EDITOR tab (north, east in metres)\n";
    char b[160];
    auto put = [&](const char* fmt, double a1 = 0, double a2 = 0, double a3 = 0, double a4 = 0, double a5 = 0, double a6 = 0, double a7 = 0) {
        std::snprintf(b, sizeof b, fmt, a1, a2, a3, a4, a5, a6, a7);  s += b;
    };
    for (const Box& x : w.solid.boxes) if (!x.hidden) put("building %.3f %.3f %.3f %.3f %.3f\n", x.n0, x.n1, x.e0, x.e1, x.h);
    for (const Cyl& c : w.solid.cyls) {
        if (c.hidden) continue;
        s += c.tree ? "tree " : "pillar ";
        put("%.3f %.3f %.3f %.3f\n", c.n, c.e, c.r, c.h);
    }
    for (const WindZone& z : w.solid.zones) put("wind %.3f %.3f %.3f %.3f %.3f %.3f %.3f\n", z.n, z.e, z.r, z.h, z.vel.x, z.vel.y, z.vel.z);
    for (const Circle& c : w.nofly) put("nofly %.3f %.3f %.3f\n", c.n, c.e, c.r);
    for (const Circle& c : w.pads) put("pad %.3f %.3f %.3f\n", c.n, c.e, c.r);
    put("time %.3f\nfog %.3f\nrain %.3f\n", w.time_h, w.fog, w.rain);
    return s;
}

inline bool world_save(const World& w, const std::string& path) {
    std::ofstream f(path);
    if (!f) return false;
    f << world_to_text(w);
    return (bool)f;
}
