// rays.h: how far away is the first solid thing along a line? Used by the simulated rangefinder and lidar (piece L5).
// Perfect sensors: no noise, no missed returns, no glass. World axes are NED.
#pragma once
#include <algorithm>
#include <cmath>
#include "ground.h"
#include "obstacles.h"

// distance in metres along the unit direction d from o, or -1 if nothing is closer than max_m
inline double ray_distance(const Obstacles& ob, const Ground* g, Vec3 o, Vec3 d, double max_m) {
    double best = max_m;  bool hit = false;
    auto take = [&](double t) { if (t > 0 && t < best) { best = t;  hit = true; } };
    for (const Box& b : ob.boxes) {                      // the box spans z from -h (roof) to 0 (ground)
        const double lo[3] = {b.n0, b.e0, -b.h}, hi[3] = {b.n1, b.e1, 0}, p[3] = {o.x, o.y, o.z}, v[3] = {d.x, d.y, d.z};
        double t0 = 0, t1 = best;  bool ok = true;
        for (int i = 0; i < 3 && ok; ++i) {
            if (std::fabs(v[i]) < 1e-12) { ok = p[i] >= lo[i] && p[i] <= hi[i];  continue; }
            double a = (lo[i] - p[i]) / v[i], c = (hi[i] - p[i]) / v[i];
            if (a > c) std::swap(a, c);
            t0 = std::max(t0, a);  t1 = std::min(t1, c);  ok = t0 <= t1;
        }
        if (ok) take(t0);
    }
    for (const Cyl& c : ob.cyls) {
        const double px = o.x - c.n, py = o.y - c.e, A = d.x * d.x + d.y * d.y, B = 2 * (px * d.x + py * d.y), C = px * px + py * py - c.r * c.r;
        if (A > 1e-12) {                                                 // the side
            const double q = B * B - 4 * A * C;
            if (q >= 0) { const double t = (-B - std::sqrt(q)) / (2 * A), h = -(o.z + t * d.z);  if (h >= 0 && h <= c.h) take(t); }
        }
        if (std::fabs(d.z) > 1e-12) {                                    // the top
            const double t = (-c.h - o.z) / d.z;
            if (std::hypot(px + t * d.x, py + t * d.y) <= c.r) take(t);
        }
    }
    auto above = [&](double t) { const Vec3 p = o + d * t;  return -p.z - (g ? g->height(p.x, p.y) : 0.0); };
    if (!g) { if (d.z > 1e-12) take(-o.z / d.z); }
    else {                                                               // walk along the line, then halve the last step
        const double step = 0.25;
        for (double t = step; t < best; t += step) {
            if (above(t) > 0) continue;
            double a = t - step, b = t;
            for (int i = 0; i < 20; ++i) { const double m = (a + b) / 2;  (above(m) > 0 ? a : b) = m; }
            take(b);
            break;
        }
    }
    return hit ? best : -1;
}
