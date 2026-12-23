// plan.h: the waypoint plan of the ground station, as plain logic with no window (piece M3).
// A plan is a list of places in metres north and east of the drone's start, a height and a wait time for each, an optional landing at the end,
// and an optional fence. This file can say how far and how long the plan is, what is wrong with it, and can read and write the
// Mission Planner text file ("QGC WPL 110"). Ground-station code only: it uses std::vector and std::string.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <locale>
#include <sstream>
#include <string>
#include <vector>
#include "geo.h"
#include "mission.h"

namespace plan {

struct Point { float n = 0, e = 0, h = 6, hold = 0; };      // metres north, metres east, height above the start, seconds to wait there

struct Fence {
    bool circle_on = false;  float radius = 100;            // stay within this many metres of the start
    float max_height = 100;                                 // and below this height
    std::vector<float> poly_n, poly_e;                      // corners of a polygon fence; three or more switch it on
    bool poly_on() const { return poly_n.size() >= 3; }
};

struct Plan {
    std::vector<Point> pts;
    bool land_at_end = false;                               // land at the last point
    Fence fence;
    int items() const { return (int)pts.size() + (land_at_end && !pts.empty() ? 1 : 0); }     // what the drone will hold
};

// ---------------------------------------------------------------- fence
inline bool inside_poly(const Fence& f, float n, float e) {          // the classic "count the edges a ray crosses" test
    bool in = false;
    for (size_t i = 0, j = f.poly_n.size() - 1; i < f.poly_n.size(); j = i++) {
        const float ni = f.poly_n[i], ei = f.poly_e[i], nj = f.poly_n[j], ej = f.poly_e[j];
        if ((ei > e) != (ej > e) && n < (nj - ni) * (e - ei) / (ej - ei) + ni) in = !in;
    }
    return in;
}
inline bool inside_fence(const Fence& f, float n, float e) {         // sideways only; height is checked on its own
    if (f.circle_on && std::hypot(n, e) > f.radius) return false;
    if (f.poly_on() && !inside_poly(f, n, e)) return false;
    return true;
}

// ---------------------------------------------------------------- length and time
struct Estimate { float distance_m = 0, time_s = 0, max_range_m = 0, max_h = 0; };

// Flight from the start (on the ground, 0 0 0) through every point. Each leg takes as long as its slower part: sideways at `speed`,
// up or down at `climb`. Waits are added, and the landing comes down at `climb`. The real drone's speed limits may differ.
inline Estimate estimate(const Plan& p, float speed, float climb) {
    Estimate r;  float n = 0, e = 0, h = 0;
    speed = std::max(0.1f, speed);  climb = std::max(0.1f, climb);
    for (const Point& q : p.pts) {
        const float d = std::hypot(q.n - n, q.e - e);
        r.distance_m += d;
        r.time_s += std::max(d / speed, std::fabs(q.h - h) / climb) + std::max(0.0f, q.hold);
        n = q.n;  e = q.e;  h = q.h;
        r.max_range_m = std::max(r.max_range_m, std::hypot(n, e));  r.max_h = std::max(r.max_h, h);
    }
    if (p.land_at_end && !p.pts.empty()) r.time_s += h / climb;
    return r;
}

// ---------------------------------------------------------------- checks
struct Issue { int item = -1; bool bad = true; std::string text; };   // item: 0-based place in the list, -1 for the whole plan; bad: the drone would refuse

inline std::vector<Issue> check(const Plan& p) {
    std::vector<Issue> v;
    auto add = [&](int item, bool bad, const std::string& t) { v.push_back({item, bad, t}); };
    if (p.items() > MISSION_MAX) add(-1, true, "too many items: the drone holds at most " + std::to_string(MISSION_MAX));
    const Fence& f = p.fence;
    if (f.poly_on() && !inside_poly(f, 0, 0)) add(-1, true, "the start is outside the polygon fence");
    float pn = 0, pe = 0, ph = 0;
    for (size_t i = 0; i < p.pts.size(); ++i) {
        const Point& q = p.pts[i];  const int k = (int)i;
        const bool h_ok = q.h >= 0.5f && q.h <= 100.0f;
        if (!h_ok) add(k, true, "height must be 0.5 to 100 m");
        if (q.hold < 0) add(k, true, "wait time cannot be negative");
        if (!inside_fence(f, q.n, q.e)) add(k, true, "outside the fence");
        else {                                                         // both ends fine: does the straight leg still leave the fence?
            const float d = std::hypot(q.n - pn, q.e - pe);
            const int steps = std::max(1, (int)std::ceil(d));
            for (int s = 1; s < steps; ++s) {
                const float t = (float)s / steps;
                if (!inside_fence(f, pn + (q.n - pn) * t, pe + (q.e - pe) * t)) { add(k, true, "the leg to this point leaves the fence"); break; }
            }
        }
        if (h_ok && f.max_height > 0 && q.h > f.max_height) add(k, true, "higher than the fence allows");
        if (i > 0 && std::hypot(q.n - pn, q.e - pe) < 0.5f && std::fabs(q.h - ph) < 0.5f) add(k, false, "same place as the one before");
        pn = q.n;  pe = q.e;  ph = q.h;
    }
    return v;
}
inline bool has_bad(const std::vector<Issue>& v) { for (const Issue& i : v) if (i.bad) return true;  return false; }

// ---------------------------------------------------------------- editing helpers for the map
// the point under the mouse: index of the nearest point within `reach` metres, or -1
inline int nearest_point(const Plan& p, float n, float e, float reach) {
    int best = -1;  float bd = reach;
    for (size_t i = 0; i < p.pts.size(); ++i) { const float d = std::hypot(p.pts[i].n - n, p.pts[i].e - e); if (d <= bd) { bd = d;  best = (int)i; } }
    return best;
}
// where a new point should go in the list: the place where it makes the path longest by the least (0 = before the first, size = at the end)
inline int best_insert(const Plan& p, float n, float e) {
    if (p.pts.size() < 2) return (int)p.pts.size();
    int best = (int)p.pts.size();  float add = std::hypot(n - p.pts.back().n, e - p.pts.back().e);   // appending
    for (size_t i = 1; i < p.pts.size(); ++i) {
        const Point &a = p.pts[i - 1], &b = p.pts[i];
        const float extra = std::hypot(n - a.n, e - a.e) + std::hypot(n - b.n, e - b.e) - std::hypot(b.n - a.n, b.e - a.e);
        if (extra < add) { add = extra;  best = (int)i; }
    }
    return best;
}
inline void move_item(Plan& p, int from, int to) {
    if (from < 0 || to < 0 || from >= (int)p.pts.size() || to >= (int)p.pts.size() || from == to) return;
    const Point q = p.pts[from];  p.pts.erase(p.pts.begin() + from);  p.pts.insert(p.pts.begin() + to, q);
}
inline void reverse(Plan& p) { std::reverse(p.pts.begin(), p.pts.end()); }

// ---------------------------------------------------------------- the Mission Planner text file: "QGC WPL 110"
// one line per item, separated by tabs: seq, current, frame, command, p1, p2, p3, p4, latitude, longitude, altitude, autocontinue.
// Line 0 is the home place. Command 16 is "fly to" (p1 = wait seconds), 21 is "land", 22 is "take off".
inline std::string export_wpl(const Plan& p, const geo::Origin& o) {
    std::string s = "QGC WPL 110\n";  char b[256];
    std::snprintf(b, sizeof b, "0\t1\t0\t16\t0\t0\t0\t0\t%.8f\t%.8f\t%.2f\t1\n", o.lat_deg, o.lon_deg, o.alt_m);  s += b;
    int seq = 1;  double lat = o.lat_deg, lon = o.lon_deg, alt;
    for (const Point& q : p.pts) {
        geo::from_local(Vec3{q.n, q.e, 0}, o, lat, lon, alt);
        std::snprintf(b, sizeof b, "%d\t0\t3\t16\t%.2f\t0\t0\t0\t%.8f\t%.8f\t%.2f\t1\n", seq++, std::max(0.0f, q.hold), lat, lon, q.h);  s += b;
    }
    if (p.land_at_end && !p.pts.empty()) { std::snprintf(b, sizeof b, "%d\t0\t3\t21\t0\t0\t0\t0\t%.8f\t%.8f\t0.00\t1\n", seq++, lat, lon);  s += b; }
    return s;
}

struct ImportResult {
    bool ok = false;  std::string error;                     // error: the first thing that made the file unreadable
    std::vector<std::string> notes;                          // things that were skipped or changed, in plain words
    Plan plan;  geo::Origin file_home;  bool have_home = false;
};

// `origin` is where the drone starts (metres are measured from it). When `origin_known` is false the file's own home line is used.
inline ImportResult import_wpl(const std::string& text, geo::Origin origin, bool origin_known) {
    ImportResult r;  std::istringstream in(text);  std::string line;  int lineno = 0;  bool header = false, first_row = true;
    auto note = [&](int ln, const std::string& t) { r.notes.push_back("line " + std::to_string(ln) + ": " + t); };
    while (std::getline(in, line)) {
        ++lineno;
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
        if (line.empty()) continue;
        if (!header) {
            if (line.compare(0, 7, "QGC WPL") != 0) { r.error = "not a Mission Planner waypoint file: the first line must be QGC WPL 110";  return r; }
            if (line.find("110") == std::string::npos) note(lineno, "version is not 110; reading it as 110");
            header = true;  continue;
        }
        std::istringstream ls(line);  ls.imbue(std::locale::classic());
        std::vector<double> f;  double x;
        while (ls >> x) f.push_back(x);
        if (f.size() < 12) { r.error = "line " + std::to_string(lineno) + ": expected 12 numbers, found " + std::to_string(f.size());  r.plan = Plan();  return r; }
        const int cmd = (int)f[3], frame = (int)f[2];  const double lat = f[8], lon = f[9], alt = f[10];
        if (first_row && frame == 0 && cmd == 16) {              // the home line
            r.file_home.lat_deg = lat;  r.file_home.lon_deg = lon;  r.file_home.alt_m = alt;  r.have_home = true;
            if (!origin_known) origin = r.file_home;
            first_row = false;  continue;
        }
        first_row = false;
        if (!origin_known && !r.have_home) { origin.lat_deg = lat;  origin.lon_deg = lon;  origin.alt_m = 0;  r.file_home = origin;  r.have_home = true; }
        if (cmd == 16) {
            if (lat == 0 && lon == 0) { note(lineno, "a waypoint with no place (0, 0) was skipped");  continue; }
            const Vec3 v = geo::to_local(lat, lon, 0, origin);
            Point q;  q.n = (float)(std::round(v.x * 10) / 10);  q.e = (float)(std::round(v.y * 10) / 10);  q.hold = (float)std::max(0.0, f[4]);
            if (frame == 0) q.h = (float)(alt - origin.alt_m);
            else { q.h = (float)alt;  if (frame != 3 && frame != 6) note(lineno, "height frame " + std::to_string(frame) + " not understood, height used as given"); }
            r.plan.pts.push_back(q);
        } else if (cmd == 21) {
            if (r.plan.pts.empty()) { note(lineno, "a landing with no waypoint before it was skipped");  continue; }
            if (lat != 0 || lon != 0) {                           // landing somewhere else than the last point: that place becomes a point
                const Vec3 v = geo::to_local(lat, lon, 0, origin);
                const Point& last = r.plan.pts.back();
                if (std::hypot(v.x - last.n, v.y - last.e) > 1.0) {
                    Point q = last;  q.n = (float)(std::round(v.x * 10) / 10);  q.e = (float)(std::round(v.y * 10) / 10);  q.hold = 0;  r.plan.pts.push_back(q);
                }
            }
            r.plan.land_at_end = true;
        } else if (cmd == 22) note(lineno, "take off item skipped (use the Take off button)");
        else note(lineno, "command " + std::to_string(cmd) + " is not supported, skipped");
    }
    if (!header) { r.error = "the file is empty";  return r; }
    r.ok = true;  return r;
}

}  // namespace plan
