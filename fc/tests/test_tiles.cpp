// test_tiles: map tile maths and the picture reader (piece M6b). No screen and no network.
#include <cstdio>
#include <fstream>
#include "check.h"
#include "tilemath.h"
#include "tileimg.h"

using namespace tiles;
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
    std::printf("-- degrees <-> tile numbers\n");
    CHECK(near(world_x(0, 0), 0.5, 1e-12) && near(world_y(0, 0), 0.5, 1e-12), "zoom 0: the middle of the earth is the middle of the one tile");
    CHECK(near(world_x(-180, 3), 0, 1e-12) && near(world_x(180, 3), 8, 1e-12), "zoom 3: the date line is x = 0 and x = 8");
    CHECK(near(lat_of(0, 0), 85.0511287798, 1e-8) && near(lat_of(1, 0), -85.0511287798, 1e-8), "zoom 0: the tile runs from +85.0511 to -85.0511 degrees");
    CHECK(near(lat_of(1, 1), 0.0, 1e-9), "zoom 1: the tile boundary y = 1 is the equator");
    for (double lat : {-60.0, -1.0, 12.9, 47.397, 80.0}) {
        const double y = world_y(lat, 15), x = world_x(lat * 2, 15);
        CHECK(near(lat_of(y, 15), lat, 1e-9) && near(lon_of(x, 15), lat * 2, 1e-9), "round trip degrees -> tile -> degrees");
    }
    CHECK((int)world_x(8.545, 17) == 68647 && (int)world_y(47.397, 17) == 45888, "the example place (47.397, 8.545) at zoom 17 is tile 68647 / 45888");
    std::printf("-- zoom and size\n");
    CHECK(near(metres_per_pixel(0, 0), 156543.03, 0.05), "equator zoom 0: 156543 m per pixel");
    CHECK(near(metres_per_pixel(60, 10) * 2, metres_per_pixel(60, 9), 1e-9), "one zoom level up halves the metres per pixel");
    CHECK(pick_zoom(1.0, 0, 0, 22) == 17 && pick_zoom(10.0, 0, 0, 22) == 14, "1 m per screen pixel -> zoom 17, 10 m -> zoom 14 (at the equator)");
    CHECK(pick_zoom(0.01, 0, 12, 18) == 18 && pick_zoom(1000, 0, 12, 18) == 12, "the zoom stays inside what the folder holds");
    std::printf("-- which tiles\n");
    {
        const double lat = 47.397, lon = 8.545;
        const std::vector<TileId> one = cover(lat, lon, lat + 1e-5, lon + 1e-5, 17, 100);
        const TileId home17{17, 68647, 45888};
        CHECK(one.size() == 1 && one[0] == home17, "a tiny box is one tile");
        const double xe = lon_of(68648, 17);                                      // the east edge of that tile
        CHECK(cover(lat, xe - 1e-6, lat + 1e-6, xe + 1e-6, 17, 100).size() == 2, "a box over a tile edge is two tiles");
        CHECK(cover(lat - 0.02, lon - 0.02, lat + 0.02, lon + 0.02, 17, 100).empty(), "a box that would need more than 100 tiles gives none");
        CHECK(cover(lat - 0.01, lon - 0.01, lat + 0.01, lon + 0.01, 14, 100).size() >= 4, "the same box at zoom 14 is a few tiles");
        CHECK(cover(90, -200, 95, -190, 5, 100).empty(), "a box off the map gives none");
    }
    std::printf("-- where a tile lies\n");
    {
        geo::Origin o;  o.lat_deg = 47.397;  o.lon_deg = 8.545;
        const TileId t{17, 68647, 45888};
        const LocalRect r = local_rect(t, o);
        CHECK(r.e_left <= 0 && r.e_right > 0 && r.n_top > 0 && r.n_bottom <= 0, "home lies inside its own tile");
        const double w = r.e_right - r.e_left, h = r.n_top - r.n_bottom;
        const double expect = EARTH_CIRC_M * std::cos(o.lat_deg * PI / 180) / (1 << 17);
        CHECK(near(w, expect, expect * 0.01) && near(h, w, w * 0.02), "the tile is about 207 m wide and as tall as wide (within 2 %)");
        const TileId east{17, 68648, 45888}, south{17, 68647, 45889};
        const LocalRect q = local_rect(east, o);
        CHECK(near(q.e_left, r.e_right, 1e-6) && near(q.n_top, r.n_top, 1e-6), "the next tile east starts exactly where this one ends");
        const LocalRect d = local_rect(south, o);
        CHECK(near(d.n_top, r.n_bottom, 1e-6), "the next tile south starts exactly where this one ends");
    }
    std::printf("-- borrowing a piece of a bigger tile\n");
    {
        const TileId c{5, 19, 11};
        const TileId a = ancestor(c, 2);
        const Piece p = piece_of(c, 2);
        const TileId up2{3, 4, 2};
        CHECK(a == up2 && ancestor(c, 0) == c, "two levels up: zoom 3, x 4, y 2");
        CHECK(near(p.u0, 0.75, 1e-9) && near(p.v0, 0.75, 1e-9) && near(p.size, 0.25, 1e-9), "it is the bottom-right quarter-quarter of that tile");
        const Piece z = piece_of(c, 0);
        CHECK(z.u0 == 0 && z.v0 == 0 && z.size == 1, "no borrowing: the whole picture");
    }
    const TileId t14{14, 8580, 5736}, k1{17, 68647, 45888}, k2{17, 68647, 45889}, k3{17, 1, 2}, k4{16, 1, 2};
    CHECK(tile_path("maps", "test", t14, ".png") == "maps/test/14/8580/5736.png", "the file name of a tile");
    CHECK(key_of(k1) != key_of(k2) && key_of(k3) != key_of(k4), "different tiles have different keys");
    std::printf("-- reading a picture\n");
    {
        const char* f = "test_tiles_tmp.ppm";
        { std::ofstream o(f, std::ios::binary);  o << "P6\n2 1\n255\n";  const unsigned char px[6] = {255, 0, 0, 0, 255, 0};  o.write((const char*)px, 6); }
        Image im;
        CHECK(decode_file(f, im) && im.w == 2 && im.h == 1 && im.rgba.size() == 8, "a 2 x 1 picture is read: 8 bytes of RGBA");
        CHECK(im.rgba[0] == 255 && im.rgba[1] == 0 && im.rgba[3] == 255 && im.rgba[5] == 255 && im.rgba[7] == 255, "first pixel red, second green, both fully opaque");
        { std::ofstream o(f, std::ios::binary);  o << "this is not a picture";  }
        Image bad;
        CHECK(!decode_file(f, bad), "a file that is not a picture is refused");
        std::remove(f);
        CHECK(!decode_file("no_such_tile.png", bad), "a missing file is refused");
    }
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
