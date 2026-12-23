// tilemath.h: map tiles (piece M6b). The "slippy map" scheme every web map uses: the world is one square picture cut into
// 2^z x 2^z tiles at zoom z; tile x counts east from the date line, tile y counts SOUTH from the top (y = 0 is the north edge).
// Here: degrees <-> tile numbers, which tiles cover a part of the screen, where a tile lies in metres from the drone's home,
// and how to borrow a piece of a bigger (lower zoom) tile when the sharp one is missing. No screen, no files: all testable.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>
#include "geo.h"

namespace tiles {

constexpr double PI = 3.14159265358979323846;
constexpr double MAX_LAT = 85.0511287798066;                // beyond this the web map square ends
constexpr double EARTH_CIRC_M = 40075016.686;               // length of the equator, metres

struct TileId { int z = 0, x = 0, y = 0; };
inline bool operator==(const TileId& a, const TileId& b) { return a.z == b.z && a.x == b.x && a.y == b.y; }

inline double clamp_lat(double lat) { return std::max(-MAX_LAT, std::min(MAX_LAT, lat)); }
// position on the whole-world picture at zoom z, in tile units (3.5 = the middle of tile 3)
inline double world_x(double lon_deg, int z) { return (lon_deg + 180.0) / 360.0 * std::ldexp(1.0, z); }
inline double world_y(double lat_deg, int z) {
    const double la = clamp_lat(lat_deg) * PI / 180.0;
    return (1.0 - std::asinh(std::tan(la)) / PI) / 2.0 * std::ldexp(1.0, z);
}
inline double lon_of(double x, int z) { return x / std::ldexp(1.0, z) * 360.0 - 180.0; }
inline double lat_of(double y, int z) { return std::atan(std::sinh(PI * (1.0 - 2.0 * y / std::ldexp(1.0, z)))) * 180.0 / PI; }

// how many metres one pixel of a 256-pixel tile covers at this latitude and zoom
inline double metres_per_pixel(double lat_deg, int z) { return EARTH_CIRC_M * std::cos(lat_deg * PI / 180.0) / (256.0 * std::ldexp(1.0, z)); }

// the zoom whose pixels best match the screen's pixels (metres per screen pixel), kept inside what the folder has
inline int pick_zoom(double metres_per_screen_px, double lat_deg, int min_z, int max_z) {
    if (!(metres_per_screen_px > 0)) return max_z;
    const double ideal = std::log2(EARTH_CIRC_M * std::cos(lat_deg * PI / 180.0) / (256.0 * metres_per_screen_px));
    return std::max(min_z, std::min(max_z, (int)std::lround(ideal)));
}

// every tile that touches the box (corners in degrees); empty when it would be more than max_tiles
inline std::vector<TileId> cover(double lat_a, double lon_a, double lat_b, double lon_b, int z, int max_tiles) {
    std::vector<TileId> v;
    const int n = 1 << z;
    const double x0 = world_x(std::min(lon_a, lon_b), z), x1 = world_x(std::max(lon_a, lon_b), z);
    const double y0 = world_y(std::max(lat_a, lat_b), z), y1 = world_y(std::min(lat_a, lat_b), z);     // north has the smaller y
    const int ix0 = std::max(0, (int)std::floor(x0)), ix1 = std::min(n - 1, (int)std::floor(x1));
    const int iy0 = std::max(0, (int)std::floor(y0)), iy1 = std::min(n - 1, (int)std::floor(y1));
    if (ix1 < ix0 || iy1 < iy0) return v;
    if ((int64_t)(ix1 - ix0 + 1) * (iy1 - iy0 + 1) > max_tiles) return v;
    for (int y = iy0; y <= iy1; ++y) for (int x = ix0; x <= ix1; ++x) v.push_back({z, x, y});
    return v;
}

// where a tile lies, in metres north and east of the home point. n_top is the north edge (the picture's top).
struct LocalRect { double n_top = 0, n_bottom = 0, e_left = 0, e_right = 0; };
inline LocalRect local_rect(const TileId& t, const geo::Origin& o) {
    double npd, epd;  geo::metres_per_degree(o.lat_deg, npd, epd);
    LocalRect r;
    r.n_top = (lat_of(t.y, t.z) - o.lat_deg) * npd;      r.n_bottom = (lat_of(t.y + 1, t.z) - o.lat_deg) * npd;
    r.e_left = (lon_of(t.x, t.z) - o.lon_deg) * epd;     r.e_right = (lon_of(t.x + 1, t.z) - o.lon_deg) * epd;
    return r;
}

// the tile k zoom levels up that contains t (k = 0 gives t itself)
inline TileId ancestor(const TileId& t, int k) { return {t.z - k, t.x >> k, t.y >> k}; }
// which part of that bigger tile's picture t occupies: (u0, v0) to (u0 + size, v0 + size), each in 0..1
struct Piece { float u0 = 0, v0 = 0, size = 1; };
inline Piece piece_of(const TileId& t, int k) {
    const int s = 1 << k;
    Piece p;  p.size = 1.0f / s;  p.u0 = (float)(t.x - (t.x >> k) * s) / s;  p.v0 = (float)(t.y - (t.y >> k) * s) / s;
    return p;
}

inline std::string tile_path(const std::string& root, const std::string& set, const TileId& t, const std::string& ext) {
    return root + "/" + set + "/" + std::to_string(t.z) + "/" + std::to_string(t.x) + "/" + std::to_string(t.y) + ext;
}
inline uint64_t key_of(const TileId& t) { return ((uint64_t)t.z << 58) | ((uint64_t)t.x << 29) | (uint64_t)t.y; }

}  // namespace tiles
