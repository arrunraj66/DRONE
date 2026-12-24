// test_plan: the waypoint plan logic of the ground station (piece M3): length and time, fence and limit checks, editing helpers,
// and the Mission Planner text file ("QGC WPL 110") written and read back. No window, no drone.
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "plan.h"

using namespace plan;

static Plan make(std::initializer_list<Point> l) { Plan p;  p.pts = l;  return p; }
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
static int count_bad(const std::vector<Issue>& v, int item) { int c = 0;  for (const Issue& i : v) if (i.bad && i.item == item) ++c;  return c; }

int main() {
    std::printf("-- length and time\n");
    {
        Plan p = make({{30, 0, 10, 0}, {30, 40, 10, 0}});
        Estimate e = estimate(p, 5, 2);
        CHECK(near(e.distance_m, 70, 0.01), "two legs of 30 m and 40 m: distance 70 m");
        CHECK(near(e.time_s, 6 + 8, 0.01), "first leg: 30 m at 5 m/s = 6 s (climb 5 s fits inside); second 40 m = 8 s");
        CHECK(near(e.max_range_m, 50, 0.01) && near(e.max_h, 10, 0.01), "furthest point 50 m from the start, highest 10 m");
        p.land_at_end = true;  p.pts[1].hold = 3;
        e = estimate(p, 5, 2);
        CHECK(near(e.time_s, 14 + 3 + 5, 0.01), "a 3 s wait and a landing from 10 m at 2 m/s add 3 s and 5 s");
        CHECK(near(estimate(make({{0, 0, 20, 0}}), 5, 2).time_s, 10, 0.01), "straight up 20 m at 2 m/s takes 10 s (the climb is the slower part)");
        CHECK(estimate(Plan(), 5, 2).time_s == 0, "an empty plan takes no time");
    }
    std::printf("-- limits and fence\n");
    {
        Plan p = make({{30, 0, 6, 0}, {30, 30, 0.2f, 0}, {30, 60, 150, 0}});
        auto v = check(p);
        CHECK(count_bad(v, 0) == 0, "a point at 6 m is fine");
        CHECK(count_bad(v, 1) == 1 && count_bad(v, 2) == 1, "0.2 m and 150 m are both refused (0.5 to 100 m)");
        p = make({{10, 0, 6, -1}});
        CHECK(has_bad(check(p)), "a negative wait is refused");
        Plan big;  for (int i = 0; i < MISSION_MAX + 1; ++i) big.pts.push_back({(float)i, 0, 6, 0});
        CHECK(count_bad(check(big), -1) == 1, "51 points are too many");
        big.pts.pop_back();  big.pts.pop_back();  big.land_at_end = true;
        CHECK(count_bad(check(big), -1) == 0, "49 points plus a landing are 50 items: allowed");
        big.pts.push_back({60, 0, 6, 0});
        CHECK(count_bad(check(big), -1) == 1, "50 points plus a landing are 51 items: too many");
        p = make({{10, 0, 6, 0}, {10.1f, 0, 6.1f, 0}});
        auto w = check(p);
        CHECK(!has_bad(w) && w.size() == 1 && !w[0].bad && w[0].item == 1, "the same place twice is only a warning");
        Plan c = make({{30, 0, 6, 0}, {60, 0, 6, 0}});
        c.fence.circle_on = true;  c.fence.radius = 45;
        v = check(c);
        CHECK(count_bad(v, 0) == 0 && count_bad(v, 1) == 1, "circle fence of 45 m: 30 m is in, 60 m is out");
        c.fence.max_height = 5;
        CHECK(count_bad(check(c), 0) >= 1, "a point higher than the fence height is refused");
    }
    {   // a U-shaped fence with a notch cut out of its north side: both points inside, the straight leg between them crosses the notch
        Plan p = make({{40, -30, 6, 0}, {40, 30, 6, 0}});
        Fence& f = p.fence;
        f.poly_n = {-50, 50, 50, 20, 20, 50, 50, -50};
        f.poly_e = {-50, -50, -10, -10, 10, 10, 50, 50};
        CHECK(f.poly_on() && inside_poly(f, 0, 0) && inside_poly(f, 40, -30) && inside_poly(f, 40, 30), "polygon: the start and both points are inside");
        CHECK(!inside_poly(f, 40, 0), "polygon: the notch is outside");
        auto v = check(p);
        CHECK(count_bad(v, 0) == 0 && count_bad(v, 1) == 1, "the second leg crosses the notch and is flagged, the first is fine");
        p.pts[1] = {30, -30, 6, 0};
        CHECK(!has_bad(check(p)), "a leg that stays on one side is fine");
        p.pts[1] = {80, 0, 6, 0};
        CHECK(count_bad(check(p), 1) >= 1, "a point outside the polygon is flagged");
        Plan q;  q.fence = f;  q.fence.poly_n = {10, 50, 50};  q.fence.poly_e = {10, 10, 50};
        CHECK(count_bad(check(q), -1) == 1, "a polygon that does not contain the start is flagged for the whole plan");
    }
    std::printf("-- editing helpers\n");
    {
        Plan p = make({{0, 0, 6, 0}, {100, 0, 6, 0}, {100, 100, 6, 0}});
        CHECK(nearest_point(p, 98, 3, 5) == 1, "the mouse near (100, 0) picks point 2");
        CHECK(nearest_point(p, 50, 50, 5) == -1, "a mouse far from every point picks none");
        CHECK(best_insert(p, 50, 3) == 1, "a new point beside the first leg goes between point 1 and 2");
        CHECK(best_insert(p, 100, 200) == 3, "a new point beyond the end goes at the end");
        CHECK(best_insert(make({{1, 1, 6, 0}}), 5, 5) == 1, "with one point the new one goes after it");
        move_item(p, 0, 2);
        CHECK(p.pts[2].n == 0 && p.pts[0].n == 100 && p.pts[1].e == 100, "move_item sends the first point to the end");
        move_item(p, 5, 0);  CHECK(p.pts.size() == 3, "move_item with a bad number does nothing");
        reverse(p);  CHECK(p.pts[0].n == 0 && p.pts[2].n == 100, "reverse turns the list around");
    }
    std::printf("-- the Mission Planner file\n");
    {
        geo::Origin o;  o.lat_deg = 12.97;  o.lon_deg = 77.59;  o.alt_m = 900;
        Plan p = make({{30, 0, 10, 0}, {30, 40, 12, 4}, {-20.5f, 15.2f, 6, 0}});
        p.land_at_end = true;
        const std::string s = export_wpl(p, o);
        CHECK(s.compare(0, 12, "QGC WPL 110\n") == 0, "the file starts with QGC WPL 110");
        int lines = 0;  for (char ch : s) if (ch == '\n') ++lines;
        CHECK(lines == 6, "header + home + 3 waypoints + land = 6 lines");
        ImportResult r = import_wpl(s, o, true);
        CHECK(r.ok && r.plan.pts.size() == 3 && r.plan.land_at_end && r.notes.empty(), "written then read back: 3 points, landing, no notes");
        bool same = r.plan.pts.size() == 3;
        for (size_t i = 0; same && i < 3; ++i)
            same = near(r.plan.pts[i].n, p.pts[i].n, 0.06) && near(r.plan.pts[i].e, p.pts[i].e, 0.06) && near(r.plan.pts[i].h, p.pts[i].h, 0.01) && near(r.plan.pts[i].hold, p.pts[i].hold, 0.01);
        CHECK(same, "every place, height and wait comes back within 6 cm");
        CHECK(r.have_home && near(r.file_home.lat_deg, 12.97, 1e-7), "the home line is read");

        // a file the way Mission Planner writes it: Windows line ends, a take off item, absolute and relative heights, a return-to-launch
        const std::string mp =
            "QGC WPL 110\r\n"
            "0\t1\t0\t16\t0\t0\t0\t0\t10.00000000\t20.00000000\t900.0\t1\r\n"
            "1\t0\t3\t22\t0\t0\t0\t0\t0\t0\t8\t1\r\n"
            "2\t0\t3\t16\t2\t0\t0\t0\t10.00010000\t20.00000000\t8\t1\r\n"
            "3\t0\t0\t16\t0\t0\t0\t0\t10.00010000\t20.00020000\t906\t1\r\n"
            "4\t0\t3\t20\t0\t0\t0\t0\t0\t0\t0\t1\r\n";
        r = import_wpl(mp, geo::Origin{10.0, 20.0, 900}, true);
        double npd, epd;  geo::metres_per_degree(10.0, npd, epd);
        CHECK(r.ok && r.plan.pts.size() == 2, "Mission Planner file: two waypoints kept");
        CHECK(r.plan.pts.size() == 2 && near(r.plan.pts[0].n, 0.0001 * npd, 0.06) && near(r.plan.pts[0].hold, 2, 1e-6) && near(r.plan.pts[0].h, 8, 1e-6), "first waypoint: 11.1 m north, wait 2 s, height 8 m");
        CHECK(r.plan.pts.size() == 2 && near(r.plan.pts[1].e, 0.0002 * epd, 0.06) && near(r.plan.pts[1].h, 6, 1e-6), "second waypoint: absolute altitude 906 m is 6 m above the start at 900 m");
        CHECK(r.notes.size() == 2 && !r.plan.land_at_end, "the take off item and the return-to-launch item are skipped with a note each");
        r = import_wpl(mp, geo::Origin{}, false);
        CHECK(r.ok && r.plan.pts.size() == 2 && near(r.plan.pts[0].n, 0.0001 * npd, 0.06), "with no known start the file's own home line is the start");
        r = import_wpl("QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\t10\t20\t0\t1\n1\t0\t3\t16\t0\t0\t0\t0\t10.0001\t20\t5\t1\n2\t0\t3\t21\t0\t0\t0\t0\t10.0003\t20\t0\t1\n", geo::Origin{10, 20, 0}, true);
        CHECK(r.ok && r.plan.pts.size() == 2 && r.plan.land_at_end && near(r.plan.pts[1].n, 0.0003 * npd, 0.06), "a landing at another place becomes a point, then a landing");
        CHECK(!import_wpl("hello\n1 2 3\n", o, true).ok, "a file without the QGC WPL line is refused");
        r = import_wpl("QGC WPL 110\n0 1 0 16 0 0 0 0 10 20 0\n", o, true);
        CHECK(!r.ok && r.error.find("line 2") != std::string::npos, "a line with 11 numbers is refused, naming the line");
        CHECK(!import_wpl("", o, true).ok, "an empty file is refused");
        r = import_wpl("QGC WPL 110\n0 1 0 16 0 0 0 0 10 20 0 1\n1 0 3 16 0 0 0 0 0 0 5 1\n", o, true);
        CHECK(r.ok && r.plan.pts.empty() && r.notes.size() == 1, "a waypoint at 0, 0 is skipped with a note");
    }
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
