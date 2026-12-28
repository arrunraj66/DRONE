// geofence.h: keep-in and no-go shapes, and rally points, for the flight code. Fixed arrays, nothing is ever allocated.
#pragma once
#include <cmath>
#include <cstdint>

constexpr int FENCE_PTS_MAX = 64, FENCE_ZONES_MAX = 8, RALLY_MAX = 10;

struct FenceZone { bool keep_out = false;  int first = 0, count = 0; };      // a polygon: `count` corners starting at `first`
struct GeoFence {                              // as the ground station sends it: latitude and longitude
    double lat[FENCE_PTS_MAX] = {}, lon[FENCE_PTS_MAX] = {};
    FenceZone zone[FENCE_ZONES_MAX];
    int npts = 0, nzones = 0;
    void clear() { npts = nzones = 0; }
};
struct RallyList { double lat[RALLY_MAX] = {}, lon[RALLY_MAX] = {};  int n = 0; };

// the same shapes in metres north / east, which is what the checks use
struct LocalFence {
    double n[FENCE_PTS_MAX] = {}, e[FENCE_PTS_MAX] = {};
    FenceZone zone[FENCE_ZONES_MAX];
    int nzones = 0;

    bool inside(const FenceZone& z, double pn, double pe) const {      // count the edges a ray crosses
        bool in = false;
        for (int i = z.first, j = z.first + z.count - 1; i < z.first + z.count; j = i++)
            if ((e[i] > pe) != (e[j] > pe) && pn < (n[j] - n[i]) * (pe - e[i]) / (e[j] - e[i]) + n[i]) in = !in;
        return in;
    }
    bool allowed(double pn, double pe) const {                          // inside every keep-in shape and outside every no-go
        for (int k = 0; k < nzones; ++k) if (inside(zone[k], pn, pe) == zone[k].keep_out) return false;
        return true;
    }
    // may the drone fly the straight line a -> b? If it starts somewhere forbidden only the far end is checked, so it can get out.
    bool path_ok(double an, double ae, double bn, double be) const {
        if (!allowed(bn, be)) return false;
        if (!allowed(an, ae)) return true;
        const double rn = bn - an, re = be - ae;
        for (int k = 0; k < nzones; ++k) {
            const FenceZone& z = zone[k];
            for (int i = z.first, j = z.first + z.count - 1; i < z.first + z.count; j = i++) {
                const double sn = n[i] - n[j], se = e[i] - e[j], den = rn * se - re * sn;
                if (std::fabs(den) < 1e-12) continue;                    // parallel
                const double t = ((n[j] - an) * se - (e[j] - ae) * sn) / den, u = ((n[j] - an) * re - (e[j] - ae) * rn) / den;
                if (t >= 0 && t <= 1 && u >= 0 && u <= 1) return false;
            }
        }
        return true;
    }
};
