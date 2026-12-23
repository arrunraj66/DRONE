// ground.h: the height of the ground (piece L6). Flat round the start (so the town, pads and gates sit where they were), hills further out.
// The hills are either made up (smooth waves) or, if maps/terrain/terrain.asc exists (tools/fetch_dem.py), real heights from that file.
// Heights are metres relative to the start. Simplification: the ground pushes straight up, so a steep slope does not make the drone slide.
#pragma once
#include <algorithm>
#include <cmath>
#include "geo.h"
#include "terrain.h"

struct Ground {
    double amp_m = 6;                 // height of the made-up hills
    double flat_radius_m = 60;        // flat up to here, then the hills grow over the same distance again
    terrain::Grid dem;                // real heights (empty = use the made-up hills)
    geo::Origin origin;               // where north 0, east 0 is
    bool real() const { return dem.ok(); }

    double height(double n, double e) const {
        const double r = std::sqrt(n * n + e * e);
        double k = std::min(1.0, std::max(0.0, (r - flat_radius_m) / std::max(1.0, flat_radius_m)));
        if (k <= 0) return 0;
        k = k * k * (3 - 2 * k);                                          // ease in
        if (dem.ok()) {
            double npd, epd;  geo::metres_per_degree(origin.lat_deg, npd, epd);
            bool a = false, b = false;
            const double h = dem.height(origin.lat_deg + n / npd, origin.lon_deg + e / epd, a), h0 = dem.height(origin.lat_deg, origin.lon_deg, b);
            return a && b ? k * (h - h0) : 0;
        }
        return k * amp_m * (0.55 * std::sin(n / 37.0 + 1.3) * std::cos(e / 29.0) + 0.30 * std::sin((n + e) / 17.0) + 0.15 * std::cos((n - 2 * e) / 9.0) + 0.6);
    }
};
