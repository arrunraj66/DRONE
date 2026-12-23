// obstacles.h: solid things in the simulated world (piece 48): buildings (boxes), pillars and tree trunks (upright cylinders),
// and wind zones. Pure data plus one geometry question: "is this ball inside something, and which way is out?".
// World axes are NED (x north, y east, z DOWN), so a height above the ground is -z. The ground itself is not here: it is in quadsim.cpp.
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include "vec3.h"

struct Box {                                   // a building: a block standing on the ground
    double n0, n1, e0, e1;                     // north range and east range, m
    double h;                                  // height of the roof above the ground, m
    Vec3 vel{0, 0, 0};                         // how fast the block itself moves (a rover, a moving wall), world NED m/s; 0 = standing still
    bool hidden = false;                       // solid, but drawn and saved by someone else (the OpenStreetMap scenery)
};
struct Cyl {                                   // a pillar or a tree trunk standing on the ground
    double n, e, r, h;                         // centre north/east, radius, height, m
    bool tree = false;                         // only for the pictures: true draws a crown on top
    bool hidden = false;                       // solid, but drawn and saved by someone else (the OpenStreetMap scenery)
    Vec3 vel{0, 0, 0};                         // how fast it moves, world NED m/s; 0 = standing still
};
struct WindZone {                              // a column of moving air: pushes the air velocity by `vel` inside the column
    double n, e, r, h;                         // centre, radius, height of the column, m
    Vec3 vel;                                  // extra air velocity inside it, world NED, m/s (x north, y east, z down)
};

struct Obstacles {
    std::vector<Box> boxes;
    std::vector<Cyl> cyls;
    std::vector<WindZone> zones;
    bool any() const { return !boxes.empty() || !cyls.empty(); }

    // Is a ball of radius r at point p (world NED) touching or inside a solid? If so: how deep, and the unit direction that gets it out.
    // The ball is treated as a point and every solid is grown by r. The way out is the nearest face (a side or the roof).
    // If surf_vel is given, it receives the velocity of the solid that was hit (so a moving roof can carry the drone and a moving wall can push it).
    bool probe(Vec3 p, double r, double* depth, Vec3* normal, Vec3* surf_vel = nullptr) const {
        const double ht = -p.z;
        double best = 0;  Vec3 bn{0, 0, 0}, bv{0, 0, 0};  bool hit = false;
        auto consider = [&](double d, Vec3 n, const Vec3& v) { if (d > best) { best = d;  bn = n;  bv = v;  hit = true; } };
        for (const Box& b : boxes) {
            if (p.x < b.n0 - r || p.x > b.n1 + r || p.y < b.e0 - r || p.y > b.e1 + r || ht > b.h + r) continue;
            double d[5] = {p.x - (b.n0 - r), (b.n1 + r) - p.x, p.y - (b.e0 - r), (b.e1 + r) - p.y, (b.h + r) - ht};
            const Vec3 n[5] = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}};
            int k = 0;  for (int i = 1; i < 5; ++i) if (d[i] < d[k]) k = i;
            consider(d[k], n[k], b.vel);
        }
        for (const Cyl& c : cyls) {
            const double dn = p.x - c.n, de = p.y - c.e, dist = std::sqrt(dn * dn + de * de);
            if (dist > c.r + r || ht > c.h + r) continue;
            const double side = c.r + r - dist, top = (c.h + r) - ht;
            if (side < top) consider(side, dist > 1e-9 ? Vec3{dn / dist, de / dist, 0} : Vec3{1, 0, 0}, c.vel);
            else consider(top, Vec3{0, 0, -1}, c.vel);
        }
        if (hit) { *depth = best;  *normal = bn;  if (surf_vel) *surf_vel = bv; }
        return hit;
    }

    // The extra air velocity at point p (sum over the zones that contain it).
    Vec3 wind_at(Vec3 p) const {
        Vec3 w{0, 0, 0};
        for (const WindZone& z : zones) {
            const double dn = p.x - z.n, de = p.y - z.e;
            if (dn * dn + de * de <= z.r * z.r && -p.z <= z.h && -p.z >= -1.0) w = w + z.vel;
        }
        return w;
    }
};
