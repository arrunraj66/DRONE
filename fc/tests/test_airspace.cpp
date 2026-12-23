// test_airspace: airports, their distance bands and the plan warnings they give (piece M6d). Made-up airport, no screen.
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "plan_airspace.h"

using namespace plan;
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
static bool has_text(const std::vector<Issue>& v, const char* t) { for (const Issue& i : v) if (i.text.find(t) != std::string::npos) return true;  return false; }
static Plan make(std::initializer_list<Point> l) { Plan p;  p.pts = l;  return p; }
static const double M_PER_DEG_LON = 111194.9266 * std::cos(47.0 * 3.14159265358979323846 / 180.0);       // about 75.8 km

int main() {
    std::printf("-- the file\n");
    const airspace::Parsed r = airspace::parse("# my airports\n\nairport 47.0 8.1317 0 North Field  # the name is the rest of the line\nairport 12.5 77.25 2500\n");
    CHECK(r.ok && r.list.size() == 2 && r.list[0].name == "North Field" && near(r.list[0].lon, 8.1317, 1e-9) && near(r.list[1].perimeter_m, 2500, 1e-9), "two airports are read; comments and blank lines are skipped");
    CHECK(r.list[1].name == "airport 2", "an airport without a name gets a number");
    CHECK(!airspace::parse("airport 47 8\n").ok, "a line with too few numbers is refused");
    const airspace::Parsed bad = airspace::parse("airport 47 8 0 A\nrunway 1 2 3\n");
    CHECK(!bad.ok && bad.error.find("line 2") != std::string::npos && bad.list.empty(), "an unknown word is refused and the message names the line");
    CHECK(!airspace::parse("airport 95 8 0 A\n").ok && !airspace::parse("airport 47 8 -5 A\n").ok && !airspace::parse("airport 47 8 30000 A\n").ok, "a latitude over 90, a negative or a huge edge distance is refused");
    CHECK(!airspace::load("no_such_airports.cfg").ok, "a missing file is refused");
    std::printf("-- distance and bands\n");
    CHECK(near(airspace::distance_m(0, 0, 1, 0), 111195, 100), "one degree of latitude is about 111.2 km");
    CHECK(near(airspace::distance_m(47, 8, 47, 9), M_PER_DEG_LON, 300), "one degree of longitude at 47 N is about 76 km");
    airspace::Airport a;  a.name = "Test";  a.lat = 47.0;  a.lon = 8.0;  a.perimeter_m = 0;
    auto east_km = [&](double km) { return 8.0 + km * 1000.0 / M_PER_DEG_LON; };
    CHECK(airspace::band_of(a, 47.0, east_km(4.5)) == 0 && airspace::band_of(a, 47.0, east_km(5.5)) == 1, "4.5 km is inside the first ring, 5.5 km is in the second");
    CHECK(airspace::band_of(a, 47.0, east_km(9)) == 2 && airspace::band_of(a, 47.0, east_km(13)) == 3, "9 km is in the third band, 13 km is beyond");
    a.perimeter_m = 2000;
    CHECK(airspace::band_of(a, 47.0, east_km(6.5)) == 0 && airspace::band_of(a, 47.0, east_km(7.5)) == 1, "with the edge 2 km out, the rings move out by 2 km");
    std::printf("-- plan warnings\n");
    airspace::Airport ap;  ap.name = "North Field";  ap.lat = 47.0;  ap.lon = 8.0 + 10000.0 / M_PER_DEG_LON;  ap.perimeter_m = 0;      // 10 km east of home
    const std::vector<airspace::Airport> list{ap};
    geo::Origin o;  o.lat_deg = 47.0;  o.lon_deg = 8.0;
    CHECK(airspace_issues(make({{0, 100, 30, 0}}), {}, o).empty() && airspace_issues(Plan(), list, o).empty(), "no airports or no plan: no warnings");
    CHECK(airspace_issues(make({{0, -500, 50, 0}, {0, -4000, 50, 0}}), list, o).empty(), "away to the west at 50 m: no warnings");
    CHECK(airspace_issues(make({{0, 100, 30, 0}}), list, o).empty(), "home is 10 km from the airport; 30 m is under the 60 m limit: no warning");
    {
        const std::vector<Issue> v = airspace_issues(make({{0, 100, 80, 0}}), list, o);
        CHECK(v.size() == 1 && v[0].item == 0 && !v[0].bad && has_text(v, "8-12 km from North Field") && has_text(v, "60 m"), "80 m in the 8-12 km band: one warning naming the airport and the 60 m limit");
    }
    {
        const std::vector<Issue> v = airspace_issues(make({{0, 100, 20, 0}, {0, 4500, 20, 0}}), list, o);
        CHECK(v.size() == 1 && v[0].item == 1 && has_text(v, "5-8 km"), "a leg that reaches 5.5 km from the airport: the 5-8 km warning, at any height");
    }
    {
        const std::vector<Issue> v = airspace_issues(make({{0, 100, 20, 0}, {0, 8000, 20, 0}}), list, o);
        CHECK(v.size() == 1 && v[0].item == 1 && has_text(v, "within 5 km"), "a leg that goes on to 2 km from the airport: only the most serious warning, once");
    }
    {
        const std::vector<Issue> v = airspace_issues(make({{0, 100, 20, 0}, {5000, 100, 20, 0}, {0, 50, 20, 0}}), list, o);
        CHECK(v.empty(), "a loop 10 km from the airport at 20 m: nothing to say");
    }
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
