// plan_terrain.h: what the ground says about a plan (piece M6c): legs that come close to the ground or run into a hill.
// WARNINGS only (the drone itself does not know the ground). Heights in a plan are metres above HOME, so the ground under home is the
// reference: clearance = flight height + (ground at home - ground at that place). Needs the Copernicus surface model: it includes
// trees and buildings, so a small clearance over it is still a real margin. Ground-station code only.
#pragma once
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "geo.h"
#include "plan.h"
#include "terrain.h"

namespace plan {

constexpr double TERRAIN_MIN_CLEARANCE_M = 5.0;         // closer to the ground than this gets a warning
constexpr double TERRAIN_STEP_M = 10.0;                 // how often along a leg the ground is looked at (the grid squares are about 30 m)

// the clearance at north n, east e (metres from home) for a flight height h; false when the grid has no ground there
inline bool clearance_at(const terrain::Grid& g, const geo::Origin& o, double ground_home, double n, double e, double h, double& clr, double& rise) {
    double lat, lon, alt;  geo::from_local({n, e, 0}, o, lat, lon, alt);
    bool have;  const double gz = g.height(lat, lon, have);
    if (!have) return false;
    rise = gz - ground_home;  clr = h - rise;
    return true;
}

inline std::vector<Issue> terrain_issues(const Plan& p, const terrain::Grid& g, const geo::Origin& o) {
    std::vector<Issue> v;
    if (!g.ok() || p.pts.empty()) return v;
    bool have_home;  const double gh = g.height(o.lat_deg, o.lon_deg, have_home);
    if (!have_home) return v;                                       // no ground under home: nothing to measure from
    double pn = 0, pe = 0, ph = (double)p.pts[0].h;
    for (size_t i = 0; i < p.pts.size(); ++i) {
        const Point& q = p.pts[i];
        const double d = std::hypot(q.n - pn, q.e - pe);  const int steps = std::max(1, (int)std::ceil(d / TERRAIN_STEP_M));
        double worst = 1e9, worst_rise = 0;
        for (int s = 1; s <= steps; ++s) {
            const double t = (double)s / steps, h = ph + (q.h - ph) * t;
            double clr, rise;
            if (clearance_at(g, o, gh, pn + (q.n - pn) * t, pe + (q.e - pe) * t, h, clr, rise) && clr < worst) { worst = clr;  worst_rise = rise; }
        }
        char b[200];
        if (worst < 0) { std::snprintf(b, sizeof b, "the leg to this point runs into the ground (a hill %.0f m above home, %.0f m higher than the flight)", worst_rise, -worst);  v.push_back({(int)i, false, b}); }
        else if (worst < TERRAIN_MIN_CLEARANCE_M) { std::snprintf(b, sizeof b, "the leg to this point gets down to %.0f m above the ground (ground %.0f m above home there)", worst, worst_rise);  v.push_back({(int)i, false, b}); }
        pn = q.n;  pe = q.e;  ph = q.h;
    }
    return v;
}

}  // namespace plan
