// plan_airspace.h: what the airports say about a plan (piece M6d). Warnings only (the drone knows nothing about airports).
// Heights in a plan are metres above home; they stand in for "height above ground" here. One warning per leg, the most serious one.
#pragma once
#include <cmath>
#include <string>
#include <vector>
#include "airspace.h"
#include "geo.h"
#include "plan.h"

namespace plan {

constexpr double AIRSPACE_STEP_M = 25.0;                 // how often along a leg the distance to the airports is looked at

inline std::vector<Issue> airspace_issues(const Plan& p, const std::vector<airspace::Airport>& air, const geo::Origin& o) {
    std::vector<Issue> v;
    if (air.empty() || p.pts.empty()) return v;
    double pn = 0, pe = 0, ph = (double)p.pts[0].h;
    for (size_t i = 0; i < p.pts.size(); ++i) {
        const Point& q = p.pts[i];
        const double d = std::hypot(q.n - pn, q.e - pe);  const int steps = std::max(1, (int)std::ceil(d / AIRSPACE_STEP_M));
        int worst = 3;  const airspace::Airport* who = nullptr;
        for (int s = (i == 0 ? 0 : 1); s <= steps; ++s) {                 // the first leg also counts its start, the home point
            const double t = (double)s / steps, h = ph + (q.h - ph) * t;
            double lat, lon, alt;  geo::from_local({pn + (q.n - pn) * t, pe + (q.e - pe) * t, 0}, o, lat, lon, alt);
            for (const airspace::Airport& a : air) {
                const int b = airspace::band_of(a, lat, lon);
                const bool hit = b <= 1 || (b == 2 && h > airspace::LIMITED_HEIGHT_M);
                if (hit && b < worst) { worst = b;  who = &a; }
            }
        }
        if (who) {
            const std::string name = who->name;
            if (worst == 0) v.push_back({(int)i, false, "the leg to this point goes within 5 km of the edge of " + name + ": treat as a no-drone zone (check the Digital Sky map)"});
            else if (worst == 1) v.push_back({(int)i, false, "the leg to this point is 5-8 km from " + name + ": air traffic permission is needed at any height"});
            else v.push_back({(int)i, false, "the leg to this point is 8-12 km from " + name + " and higher than 60 m (200 ft): air traffic permission is needed"});
        }
        pn = q.n;  pe = q.e;  ph = q.h;
    }
    return v;
}

}  // namespace plan
