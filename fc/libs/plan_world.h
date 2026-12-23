// plan_world.h: what the simulated world says about a plan (piece M6a). Buildings, pillars and tree trunks that a leg would hit,
// and no-fly circles it would cross. These are WARNINGS (the drone itself knows nothing of them); plan.h has the checks the drone would refuse.
// The world is the one in config/world.cfg (sim/quadsim/world.h). Ground-station code only.
#pragma once
#include <cmath>
#include <string>
#include <vector>
#include "plan.h"
#include "world.h"

namespace plan {

constexpr double WORLD_MARGIN_M = 1.0;                    // room to keep around a solid thing: the size of the drone and a little more

// What solid thing is at north n, east e, height h? Empty when the place is free.
inline std::string solid_at(const World& w, double n, double e, double h) {
    const double m = WORLD_MARGIN_M;
    for (const Box& b : w.solid.boxes)
        if (n >= b.n0 - m && n <= b.n1 + m && e >= b.e0 - m && e <= b.e1 + m && h < b.h + m) return "a building (roof " + std::to_string((int)std::lround(b.h)) + " m)";
    for (const Cyl& c : w.solid.cyls)
        if (std::hypot(n - c.n, e - c.e) <= c.r + m && h < c.h + m) return c.tree ? "a tree" : "a pillar";
    return "";
}
inline bool in_nofly(const World& w, double n, double e) {
    for (const Circle& c : w.nofly) if (std::hypot(n - c.n, e - c.e) <= c.r) return true;
    return false;
}

// One warning at most per point for solid things and one for no-fly circles. The first leg is flown at the height of the first point
// (the drone has climbed there first); the other legs change height in a straight line from one point to the next.
inline std::vector<Issue> world_issues(const Plan& p, const World& w) {
    std::vector<Issue> v;
    double pn = 0, pe = 0, ph = p.pts.empty() ? 0.0 : (double)p.pts[0].h;
    for (size_t i = 0; i < p.pts.size(); ++i) {
        const Point& q = p.pts[i];  const int k = (int)i;
        std::string hit = solid_at(w, q.n, q.e, q.h);
        if (!hit.empty()) v.push_back({k, false, "this point is inside " + hit});
        else {
            const double d = std::hypot(q.n - pn, q.e - pe);  const int steps = std::max(1, (int)std::ceil(d / 0.5));
            for (int s = 1; s < steps && hit.empty(); ++s) {
                const double t = (double)s / steps;
                hit = solid_at(w, pn + (q.n - pn) * t, pe + (q.e - pe) * t, ph + (q.h - ph) * t);
            }
            if (!hit.empty()) v.push_back({k, false, "the leg to this point passes through " + hit});
        }
        bool nf = in_nofly(w, q.n, q.e);
        if (nf) v.push_back({k, false, "this point is inside a no-fly circle"});
        else {
            const double d = std::hypot(q.n - pn, q.e - pe);  const int steps = std::max(1, (int)std::ceil(d / 0.5));
            for (int s = 1; s < steps && !nf; ++s) { const double t = (double)s / steps;  nf = in_nofly(w, pn + (q.n - pn) * t, pe + (q.e - pe) * t); }
            if (nf) v.push_back({k, false, "the leg to this point crosses a no-fly circle"});
        }
        pn = q.n;  pe = q.e;  ph = q.h;
    }
    return v;
}

}  // namespace plan
