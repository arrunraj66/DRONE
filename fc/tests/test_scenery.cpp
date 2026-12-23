// test_scenery: the OpenStreetMap scenery: reading the file, solid boxes that follow a building's outline, and the editor leaving them alone.
#include <cstdio>
#include <string>
#include "../libs/scenery.h"
#include "world_edit.h"
#include "check.h"

int main() {
    std::printf("-- reading\n");
    const Scenery s = Scenery::parse("# c\nroad 6 0 0 10 0\nhouse 9 10 10 20 10 20 20 10 20\nwater 0 0 1 0 1 1\ngreen 0 0 2 0 2 2\ntree 5 -5 4\n");
    CHECK(s.error.empty() && s.roads.size() == 1 && s.houses.size() == 1 && s.water.size() == 1 && s.green.size() == 1 && s.trees.size() == 1, "one of each is read");
    CHECK(s.houses[0].size == 9 && s.houses[0].p.size() == 4 && s.roads[0].size == 6 && s.roads[0].p[1].n == 10, "sizes and points are right");
    CHECK(Scenery::parse("house 9 1 1 2 2\n").error.find("line 1") != std::string::npos, "a house with two corners is refused, with the line number");
    CHECK(Scenery::parse("road 6 0 0 ten 0\n").error.size() > 0 && Scenery::parse("lake 1 2\n").error.size() > 0, "bad numbers and unknown words are refused");
    CHECK(Scenery::load("no/such/file").empty() && Scenery::load("no/such/file").error.empty(), "no file: empty scenery, no complaint");

    std::printf("-- solid buildings and trees\n");
    World w;
    const int n = add_solids(s, w);
    CHECK(n >= 6 && (int)w.solid.boxes.size() == n && w.solid.boxes[0].hidden && w.solid.cyls.size() == 1 && w.solid.cyls[0].hidden, "a 10 m house becomes strips of hidden boxes, the tree a hidden trunk");
    double depth;  Vec3 nrm;
    CHECK(w.solid.probe({15, 15, -3}, 0.2, &depth, &nrm), "the middle of the house is solid");
    CHECK(!w.solid.probe({15, 25, -3}, 0.2, &depth, &nrm) && !w.solid.probe({15, 15, -12}, 0.2, &depth, &nrm), "beside it and above its 9 m roof is free");
    const Scenery tri = Scenery::parse("house 5 0 0 30 0 0 30\n");                           // a triangle: (0,0) (30,0) (0,30)
    World t;  add_solids(tri, t);
    CHECK(t.solid.probe({5, 5, -2}, 0.1, &depth, &nrm) && !t.solid.probe({24, 24, -2}, 0.1, &depth, &nrm), "a triangular house is solid inside the triangle only, not in its bounding square");

    std::printf("-- the editor leaves them alone\n");
    CHECK(!world_pick(w, 15, 15).ok() && !world_pick(w, 5, -5).ok(), "a click cannot pick scenery");
    const WHit mine = world_add(w, WKind::Building, 50, 50);
    const std::string text = world_to_text(w);
    CHECK(mine.ok() && world_pick(w, 50, 50).ok() && World::parse(text).solid.boxes.size() == 1 && World::parse(text).solid.cyls.empty(), "saving writes only your own things, not the scenery");
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
