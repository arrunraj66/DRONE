// test_terrain: the ground-height grid and the plan warnings that come from it (piece M6c). Made-up ground, no screen, no network.
#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>
#include "check.h"
#include "plan_terrain.h"

using namespace plan;
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
static bool has_text(const std::vector<Issue>& v, const char* t) { for (const Issue& i : v) if (i.text.find(t) != std::string::npos) return true;  return false; }
static Plan make(std::initializer_list<Point> l) { Plan p;  p.pts = l;  return p; }

// 40 x 40 squares of 0.0005 degrees (about 55 m x 38 m) from 46.99 N, 7.99 E, with a round hill 60 m high at (47.0 N, 8.003 E)
static std::string hill_grid() {
    std::ostringstream o;
    o << "ncols 40\nnrows 40\nxllcorner 7.99\nyllcorner 46.99\ncellsize 0.0005\nNODATA_value -9999\n";
    for (int r = 0; r < 40; ++r) {
        for (int c = 0; c < 40; ++c) {
            const double lat = 47.01 - (r + 0.5) * 0.0005, lon = 7.99 + (c + 0.5) * 0.0005;
            const double dn = (lat - 47.0) * 111000.0, de = (lon - 8.003) * 76000.0;
            o << (100.0 + 60.0 * std::exp(-(dn * dn + de * de) / (120.0 * 120.0))) << (c + 1 < 40 ? " " : "\n");
        }
    }
    return o.str();
}

int main() {
    std::string err;
    std::printf("-- reading the grid\n");
    const std::string small = "ncols 3\nnrows 3\nxllcorner 0\nyllcorner 0\ncellsize 1\nNODATA_value -9999\n10 20 30\n40 50 60\n70 80 90\n";
    terrain::Grid g = terrain::parse(small, err);
    CHECK(g.ok() && err.empty() && g.ncols == 3 && g.nrows == 3 && near(g.north(), 3, 1e-12), "a 3 x 3 grid is read: north edge at 3");
    bool have = false;
    CHECK(near(g.height(2.5, 0.5, have), 10, 1e-9) && have, "at the centre of the north-west square: 10");
    CHECK(near(g.height(2.5, 1.0, have), 15, 1e-9) && have, "halfway between 10 and 20: 15");
    CHECK(near(g.height(2.0, 1.0, have), 30, 1e-9) && have, "in the middle of four squares: their average, 30");
    CHECK(near(g.height(0.5, 2.5, have), 90, 1e-9) && have, "centre of the south-east square: 90");
    CHECK(near(g.height(3.0, 0.0, have), 10, 1e-9) && have, "on the very edge: the nearest value");
    g.height(3.5, 0.5, have);
    CHECK(!have, "outside the grid: no height");
    terrain::Grid h = terrain::parse("ncols 3\nnrows 3\nxllcenter 0.5\nyllcenter 0.5\ndx 1\ndy 1\nNODATA_value -9999\n10 20 30\n40 -9999 60\n70 80 90\n", err);
    CHECK(h.ok() && near(h.west, 0, 1e-12) && near(h.south, 0, 1e-12), "the xllcenter / dx / dy form gives the same corner");
    h.height(1.5, 1.5, have);
    CHECK(!have, "next to a no-data point: no height");
    CHECK(near(h.height(2.5, 0.5, have), 10, 1e-9) && have, "a square that does not touch it: fine");
    CHECK(!terrain::parse("hello\n1 2 3\n", err).ok() && !err.empty(), "a file that is not a grid is refused with a message");
    CHECK(!terrain::parse("ncols 3\nnrows 3\nxllcorner 0\nyllcorner 0\ncellsize 1\nNODATA_value -9999\n1 2 3\n", err).ok() && err.find("numbers") != std::string::npos, "too few numbers is refused");
    CHECK(!terrain::parse("ncols 2\nnrows 2\nxllcorner 0\nyllcorner 0\ndx 1\ndy 2\nNODATA_value -9999\n1 2 3 4\n", err).ok(), "squares that are not square are refused");
    CHECK(!terrain::load("no_such_grid.asc", err).ok() && err.find("cannot open") != std::string::npos, "a missing file is refused");
    std::printf("-- plan warnings\n");
    const terrain::Grid hill = terrain::parse(hill_grid(), err);
    geo::Origin o;  o.lat_deg = 47.0;  o.lon_deg = 8.0;
    bool hv;  const double home_z = hill.height(o.lat_deg, o.lon_deg, hv);
    CHECK(hill.ok() && hv && home_z > 99.5 && home_z < 104, "the made-up hill grid is read; the ground at home is about 100 m");
    {
        Plan p = make({{0, -100, 20, 0}});
        CHECK(terrain_issues(p, hill, o).empty(), "a leg ending west of the hill at 20 m: no warning");
    }
    {
        Plan p = make({{0, -100, 20, 0}, {0, 360, 20, 0}});
        const std::vector<Issue> v = terrain_issues(p, hill, o);
        CHECK(v.size() == 1 && v[0].item == 1 && !v[0].bad && has_text(v, "runs into the ground"), "20 m over a 60 m hill: the leg to point 2 runs into the ground (warning, not blocking)");
    }
    {
        Plan p = make({{0, -100, 57, 0}, {0, 360, 57, 0}});
        const std::vector<Issue> v = terrain_issues(p, hill, o);
        CHECK(v.size() == 1 && v[0].item == 1 && has_text(v, "gets down to"), "57 m over the 60 m hill top (ground there is about 55 m above home): clear by only a few metres");
    }
    {
        Plan p = make({{0, -100, 90, 0}, {0, 360, 90, 0}, {-250, 360, 90, 0}});
        CHECK(terrain_issues(p, hill, o).empty(), "90 m is well above the hill: no warnings");
    }
    {
        Plan p = make({{-250, 0, 8, 0}, {-250, 120, 8, 0}});
        CHECK(terrain_issues(p, hill, o).empty(), "8 m over flat ground away from the hill: no warnings");
        Plan q = make({{-250, 0, 2, 0}});
        CHECK(has_text(terrain_issues(q, hill, o), "gets down to"), "2 m over flat ground is under the 5 m margin");
        CHECK(terrain_issues(Plan(), hill, o).empty() && terrain_issues(p, terrain::Grid(), o).empty(), "an empty plan or an empty grid gives no warnings");
    }
    {
        geo::Origin far;  far.lat_deg = 10.0;  far.lon_deg = 10.0;
        CHECK(terrain_issues(make({{0, 100, 2, 0}}), hill, far).empty(), "home outside the grid: nothing to measure from, no warnings");
    }
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
