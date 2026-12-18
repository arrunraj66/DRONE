// test_world_edit: write a world back to text, pick / add / move / resize / delete, and find the ground point under a pixel.
#include <cmath>
#include <cstdio>
#include "camray.h"
#include "check.h"
#include "world_edit.h"

int main() {
    std::puts("world_edit checks");
    { // 1) text round trip: the demo world written and read again is the same world
        World a = World::demo();
        World b = World::parse(world_to_text(a));
        CHECK(b.solid.boxes.size() == a.solid.boxes.size() && b.solid.cyls.size() == a.solid.cyls.size() && b.solid.zones.size() == a.solid.zones.size(),
              "same number of buildings, trunks and wind columns after write + read");
        CHECK(b.nofly.size() == a.nofly.size() && b.pads.size() == a.pads.size(), "same number of no-fly circles and pads");
        CHECK(std::fabs(b.solid.boxes[2].h - 22) < 1e-9 && std::fabs(b.solid.boxes[2].n1 - 44) < 1e-9, "the tall block is still 22 m high and ends at 44 m north");
        CHECK(std::fabs(b.solid.zones[0].vel.y - 6) < 1e-9 && std::fabs(b.time_h - 15.5) < 1e-9 && std::fabs(b.fog - 0.15) < 1e-9, "wind speed, hour and fog survive");
        int trees_a = 0, trees_b = 0;
        for (const Cyl& c : a.solid.cyls) trees_a += c.tree;
        for (const Cyl& c : b.solid.cyls) trees_b += c.tree;
        CHECK(trees_a == 5 && trees_b == 5, "5 trees stay trees (the pillar stays a pillar)");
    }
    { // 2) add, get, set, move, delete
        World w;
        WHit h = world_add(w, WKind::Building, 10, -3);
        WProps p;
        CHECK(h.ok() && world_get(w, h, &p) && std::fabs(p.n - 10) < 1e-9 && std::fabs(p.e + 3) < 1e-9 && std::fabs(p.a - 8) < 1e-9, "a new building is 8 m long and centred where it was put");
        p.a = 20;  p.h = 30;
        world_set(w, h, p);
        CHECK(std::fabs(w.solid.boxes[0].n0 - 0) < 1e-9 && std::fabs(w.solid.boxes[0].n1 - 20) < 1e-9 && std::fabs(w.solid.boxes[0].h - 30) < 1e-9,
              "length 20 centred at 10 north runs from 0 to 20; height 30");
        world_move(w, h, 0, 0);
        CHECK(std::fabs(w.solid.boxes[0].n0 + 10) < 1e-9 && std::fabs(w.solid.boxes[0].e1 - 4) < 1e-9, "moving keeps the size: now -10..10 north, -4..4 east");
        p.a = -5;  world_set(w, h, p);
        CHECK(w.solid.boxes[0].n1 > w.solid.boxes[0].n0, "a size of zero or less is held at a small positive size");
        WHit t = world_add(w, WKind::Tree, 5, 5), pd = world_add(w, WKind::Pad, 0, 0), wz = world_add(w, WKind::Wind, 30, 30), nf = world_add(w, WKind::NoFly, -30, 0);
        CHECK(t.ok() && pd.ok() && wz.ok() && nf.ok() && w.solid.cyls[0].tree, "every kind can be added; a tree is a tree");
        CHECK(world_delete(w, h) && w.solid.boxes.empty(), "delete removes the building");
        CHECK(!world_delete(w, h), "deleting it again says no");
        World r = World::parse(world_to_text(w));
        CHECK(r.solid.cyls.size() == 1 && r.pads.size() == 1 && r.solid.zones.size() == 1 && r.nofly.size() == 1, "what was added is in the saved text");
    }
    { // 3) picking: small solid things win over the big circles under them; the last of two overlapping items wins; empty ground gives nothing
        World w;
        world_add(w, WKind::NoFly, 0, 0);                    // radius 8 around the origin
        world_add(w, WKind::Tree, 1, 1);
        world_add(w, WKind::Building, 20, 0);                // 16..24 north, -4..4 east
        world_add(w, WKind::Building, 22, 0);                // overlaps the first one
        WHit a = world_pick(w, 1.1, 1.1), b = world_pick(w, -5, 0), c = world_pick(w, 20, 0), d = world_pick(w, 60, 60);
        CHECK(a.kind == WKind::Tree, "a point on the tree picks the tree, not the no-fly circle");
        CHECK(b.kind == WKind::NoFly, "a point inside the circle only picks the circle");
        CHECK(c.kind == WKind::Building && c.idx == 1, "where two buildings overlap, the later one is picked");
        CHECK(!d.ok(), "empty ground picks nothing");
        CHECK(world_pick(w, 1.5, 1.0).kind == WKind::Tree, "a click 0.5 m from a 0.35 m trunk still hits it (reach of 0.4 m)");
    }
    { // 4) the pixel under the mouse. Camera 30 m high looking straight down (pitch -90), yaw 0: the screen centre is right below the camera.
        double n = 99, e = 99;
        CHECK(ground_point(5, 30, -10, 0, -90, 60, 1.5, 0, 0, &n, &e) && std::fabs(n - 10) < 1e-6 && std::fabs(e - 5) < 1e-6,
              "looking straight down from (north 10, east 5), the screen centre is (10, 5)");
        // the top of the screen is north when yaw = 0; half the view height is 30 * tan(30 deg) = 17.32 m
        CHECK(ground_point(0, 30, 0, 0, -90, 60, 1.5, 0, 1, &n, &e) && std::fabs(n - 30 * std::tan(CAMRAY_PI / 6)) < 1e-6 && std::fabs(e) < 1e-6,
              "the top edge of the screen is 17.32 m north of the camera");
        CHECK(ground_point(0, 30, 0, 0, -90, 60, 1.5, 1, 0, &n, &e) && std::fabs(e - 1.5 * 30 * std::tan(CAMRAY_PI / 6)) < 1e-6, "the right edge is east, and wider by the window shape 1.5");
        CHECK(ground_point(0, 30, 0, 90, -90, 60, 1.5, 0, 1, &n, &e) && std::fabs(n) < 1e-6 && e < -17, "turned 90 deg left, the top of the screen is west");
        CHECK(!ground_point(0, 5, 0, 0, 10, 60, 1.5, 0, 0, &n, &e), "a camera looking up never sees the ground");
        // round trip: project a ground point to the screen and pick it back, for a tilted camera
        int bad = 0, tried = 0;
        const double cams[3][5] = {{3, 12, 8, 25, -40}, {-6, 20, 4, -70, -55}, {0, 40, 0, 180, -75}};
        for (const auto& c : cams)
            for (double gn = -20; gn <= 20; gn += 10)
                for (double ge = -20; ge <= 20; ge += 10) {
                    double nx, ny, bn, be;
                    if (!ground_to_ndc(c[0], c[1], c[2], c[3], c[4], 60, 1.6, gn, ge, &nx, &ny)) continue;
                    if (std::fabs(nx) > 1 || std::fabs(ny) > 1) continue;
                    ++tried;
                    if (!ground_point(c[0], c[1], c[2], c[3], c[4], 60, 1.6, nx, ny, &bn, &be) || std::fabs(bn - gn) > 1e-6 || std::fabs(be - ge) > 1e-6) ++bad;
                }
        std::printf("        (%d ground points projected to the screen and picked back)\n", tried);
        CHECK(tried > 20 && bad == 0, "project to the screen and back lands on the same ground point for three tilted cameras");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
