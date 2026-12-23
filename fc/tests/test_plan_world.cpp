// test_plan_world: the warnings a plan gets from the simulated world (piece M6a): buildings, pillars, trees, no-fly circles.
#include <cstdio>
#include <string>
#include "check.h"
#include "plan_world.h"

using namespace plan;

static Plan make(std::initializer_list<Point> l) { Plan p;  p.pts = l;  return p; }
static int count_item(const std::vector<Issue>& v, int item) { int c = 0;  for (const Issue& i : v) if (i.item == item) ++c;  return c; }
static bool has_text(const std::vector<Issue>& v, const char* t) { for (const Issue& i : v) if (i.text.find(t) != std::string::npos) return true;  return false; }

int main() {
    // a building 10..20 north, -5..5 east, 9 m tall; a pillar at (30, 0) 6 m tall; a tree at (0, 30) 5 m tall; a no-fly circle at (-30, 0) of 8 m
    const World w = World::parse(
        "building 10 20 -5 5 9\n"
        "pillar   30 0 0.5 6\n"
        "tree     0 30 0.35 5\n"
        "nofly   -30 0 8\n");
    std::printf("-- one point at a time\n");
    CHECK(solid_at(w, 15, 0, 4).find("building") != std::string::npos, "inside the block at 4 m: a building");
    CHECK(solid_at(w, 15, 0, 12).empty(), "above the roof by more than the 1 m margin: free");
    CHECK(solid_at(w, 15, 0, 9.5).find("building") != std::string::npos, "0.5 m above the roof is still too close");
    CHECK(!solid_at(w, 20.8, 0, 4).empty() && solid_at(w, 22, 0, 4).empty(), "within 1 m beside a wall is too close, 2 m is fine");
    CHECK(solid_at(w, 30, 0.4, 3) == "a pillar", "next to the pillar: a pillar");
    CHECK(solid_at(w, 0, 30, 3) == "a tree", "at the tree trunk: a tree");
    CHECK(in_nofly(w, -30, 7) && !in_nofly(w, -30, 9), "no-fly circle: 7 m from the centre is inside, 9 m is outside");
    std::printf("-- plans\n");
    {
        Plan p = make({{15, 0, 4, 0}});
        auto v = world_issues(p, w);
        CHECK(v.size() == 1 && !v[0].bad && v[0].item == 0 && has_text(v, "inside a building"), "a point inside the building: one warning, not blocking");
    }
    {
        Plan p = make({{0, -20, 5, 0}, {30, -20, 5, 0}, {30, 20, 5, 0}});
        auto v = world_issues(p, w);
        CHECK(count_item(v, 0) == 0 && count_item(v, 1) == 0, "legs along the west side, clear of everything: no warnings");
        CHECK(count_item(v, 2) == 1 && has_text(v, "passes through a pillar"), "the leg from (30,-20) to (30,20) at 5 m runs into the pillar at (30, 0): one warning for that leg");
    }
    {
        Plan p = make({{0, -20, 14, 0}, {30, -20, 14, 0}, {30, 20, 14, 0}});
        CHECK(world_issues(p, w).empty(), "the same route at 14 m is above all of it");
    }
    {
        Plan p = make({{-30, -20, 10, 0}, {-30, 20, 10, 0}});
        auto v = world_issues(p, w);
        CHECK(count_item(v, 1) == 1 && has_text(v, "crosses a no-fly circle"), "a leg across the no-fly circle: a warning on that leg");
        Plan q = make({{-30, 3, 10, 0}});
        CHECK(has_text(world_issues(q, w), "inside a no-fly circle"), "a point inside the circle: a warning");
    }
    {
        Plan p = make({{0, 0, 6, 0}, {0, 30, 2, 0}});                // the second leg goes along the ground to the tree trunk
        CHECK(has_text(world_issues(p, w), "a tree"), "a leg that ends at the tree trunk below its top: a tree is named");
        CHECK(world_issues(Plan(), w).empty(), "an empty plan has no warnings");
        CHECK(world_issues(make({{15, 0, 4, 0}}), World()).empty(), "an empty world gives no warnings");
    }
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
