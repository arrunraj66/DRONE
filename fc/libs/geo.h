// geo.h: latitude/longitude/altitude <-> metres north/east/down from a start point (the "origin").
// Used by the simulated GPS (metres -> degrees) and by the flight side (degrees -> metres).
// Method: how many metres one degree is AT THE ORIGIN's latitude (from the WGS-84 earth shape), then straight lines.
// Good to a few centimetres within a few kilometres of the origin, which is all a small drone needs.
#pragma once
#include <cmath>
#include "vec3.h"

namespace geo {
constexpr double PI = 3.14159265358979323846;
constexpr double WGS84_A  = 6378137.0;              // earth radius at the equator, metres (WGS-84)
constexpr double WGS84_E2 = 0.00669437999014;       // how squashed the earth is (eccentricity squared, WGS-84)

struct Origin { double lat_deg = 0, lon_deg = 0, alt_m = 0; };

// metres per degree of latitude (north) and of longitude (east) at a given latitude
inline void metres_per_degree(double lat_deg, double& north, double& east) {
    const double lat = lat_deg * PI / 180.0, s = std::sin(lat), w = 1.0 - WGS84_E2 * s * s;
    const double r_meridian = WGS84_A * (1.0 - WGS84_E2) / (w * std::sqrt(w));      // curvature radius going north
    const double r_prime    = WGS84_A / std::sqrt(w);                                // curvature radius going east
    north = r_meridian * PI / 180.0;
    east  = r_prime * std::cos(lat) * PI / 180.0;
}
// a GPS fix (degrees, metres above sea level) -> metres north, east, DOWN from the origin
inline Vec3 to_local(double lat_deg, double lon_deg, double alt_m, const Origin& o) {
    double npd, epd;  metres_per_degree(o.lat_deg, npd, epd);
    return {(lat_deg - o.lat_deg) * npd, (lon_deg - o.lon_deg) * epd, -(alt_m - o.alt_m)};
}
// the opposite: metres north, east, down from the origin -> degrees and altitude
inline void from_local(Vec3 ned, const Origin& o, double& lat_deg, double& lon_deg, double& alt_m) {
    double npd, epd;  metres_per_degree(o.lat_deg, npd, epd);
    lat_deg = o.lat_deg + ned.x / npd;
    lon_deg = o.lon_deg + ned.y / epd;
    alt_m   = o.alt_m - ned.z;
}
}  // namespace geo
