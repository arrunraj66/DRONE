// test_world: the world file, the obstacles the simulator hits, and the wind zones. Every number is worked out by hand in the comments.
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "quadsim.h"
#include "world.h"

static const double DT = 0.0005;                       // 2000 Hz, the rate the viewer runs the physics at

static QuadSim make(const QuadParams& p, Vec3 pos, Vec3 vel, double u) {
    QuadSim sim(p);
    sim.s.pos = pos;  sim.s.vel = vel;
    sim.set_motor_speed_to(u);
    return sim;
}

int main() {
    std::puts("world checks");
    Cfg cfg(CFG_PATH);
    QuadParams p = QuadParams::from_cfg(cfg);
    const double uh = hover_throttle(cfg);

    { // 1) the file format
        World w = World::parse("# comment\nbuilding 0 10 -5 5 8   # a block\ntree 3 4 0.3 5\npillar 1 2 0.5 6\nwind 0 0 5 10  0 4 0\nnofly 9 9 3\npad 1 1 1\ntime 6.5\nfog 0.3\nrain 0.7\n");
        CHECK(w.solid.boxes.size() == 1 && w.solid.cyls.size() == 2 && w.solid.zones.size() == 1, "building, tree, pillar and wind zone are read");
        CHECK(w.nofly.size() == 1 && w.pads.size() == 1, "nofly and pad are read");
        CHECK(w.solid.cyls[0].tree && !w.solid.cyls[1].tree, "a tree is marked as a tree, a pillar is not");
        CHECK(w.time_h == 6.5 && w.fog == 0.3 && w.rain == 0.7, "time, fog and rain are read");
        bool threw = false;
        try { World::parse("building 0 10 -5 5\n"); } catch (const std::exception& e) { threw = std::string(e.what()).find("line 1") != std::string::npos; }
        CHECK(threw, "a line with the wrong number of numbers is refused, naming the line");
        threw = false;
        try { World::parse("\n\nhouse 1 2 3\n"); } catch (const std::exception& e) { threw = std::string(e.what()).find("line 3") != std::string::npos; }
        CHECK(threw, "an unknown word is refused, naming the line");
        threw = false;
        try { World::parse("fog 2\n"); } catch (const std::exception&) { threw = true; }
        CHECK(threw, "fog above 1 is refused");
        const World d = World::demo();
        CHECK(d.solid.boxes.size() == 5 && !d.solid.cyls.empty() && d.solid.zones.size() == 1, "the built-in demo world has its buildings, trees and wind column");
    }

    { // 2) the geometry question: a point above the roof is pushed up, a point beside the wall is pushed sideways
        Obstacles o;  o.boxes.push_back({0, 10, 0, 10, 8});
        double d = 0;  Vec3 n{};
        CHECK(!o.probe(Vec3{5, 5, -9.0}, 0.5, &d, &n), "a ball 1 m above a roof of 8 m, radius 0.5, touches nothing");
        CHECK(o.probe(Vec3{5, 5, -8.2}, 0.5, &d, &n) && std::fabs(d - 0.3) < 1e-9 && n.z == -1, "0.2 m above the roof with radius 0.5 sinks 0.3 m, and the way out is up");
        CHECK(o.probe(Vec3{-0.3, 5, -4}, 0.5, &d, &n) && std::fabs(d - 0.2) < 1e-9 && n.x == -1, "0.3 m south of the wall with radius 0.5 sinks 0.2 m, and the way out is south");
        Obstacles c;  c.cyls.push_back({0, 0, 1.0, 5});
        CHECK(c.probe(Vec3{1.2, 0, -2}, 0.5, &d, &n) && std::fabs(d - 0.3) < 1e-9 && std::fabs(n.x - 1) < 1e-9, "a pillar of radius 1: a ball at 1.2 m with radius 0.5 sinks 0.3 m, pushed outwards");
    }

    { // 3) an empty world changes nothing: same drone, same fall, identical numbers
        QuadSim a = make(p, Vec3{0, 0, -20}, Vec3{0, 0, 0}, 0.3), b = make(p, Vec3{0, 0, -20}, Vec3{0, 0, 0}, 0.3);
        b.obstacles.boxes.push_back({500, 510, 500, 510, 30});            // a building a long way off
        for (int i = 0; i < 4000; ++i) { a.step({0.3, 0.3, 0.3, 0.3}, DT);  b.step({0.3, 0.3, 0.3, 0.3}, DT); }
        CHECK(a.s.pos.x == b.s.pos.x && a.s.pos.z == b.s.pos.z && a.s.vel.z == b.s.vel.z, "a building far away does not change a single digit of the flight");
    }

    { // 4) landing on a roof: the drone comes to rest with its feet on the roof
        QuadSim s = make(p, Vec3{5, 5, -24}, Vec3{0, 0, 0}, 0);          // 24 m up, over a roof 20 m high
        s.obstacles.boxes.push_back({0, 10, 0, 10, 20});
        for (int i = 0; i < 12000; ++i) s.step({0, 0, 0, 0}, DT);       // 6 s: a 4 m fall takes 0.9 s, then it settles
        const double centre_height = -s.s.pos.z;
        std::printf("        (rests with the middle %.3f m up; the roof is 20 m and the feet hang %.2f m below the middle)\n", centre_height, p.leg_drop_m);
        CHECK(std::fabs(centre_height - (20.0 + p.leg_drop_m)) < 0.03, "it rests on the roof: middle = roof + length of the legs, within 3 cm");
        CHECK(std::fabs(s.s.vel.z) < 0.05 && std::fabs(s.s.pos.x - 5) < 0.2, "it is standing still on the roof");
        CHECK(s.obstacle_depth() < 0.03, "and sinks less than 3 cm into it");
    }

    { // 5) flying into a wall: a drone running at 4 m/s at a wall 6 m ahead never gets through
        QuadSim s = make(p, Vec3{0, 0, -3}, Vec3{4, 0, 0}, uh);
        s.obstacles.boxes.push_back({6, 7, -40, 40, 30});
        double max_n = -1e9, deepest = 0;
        for (int i = 0; i < 12000; ++i) { s.step({uh, uh, uh, uh}, DT);  max_n = std::max(max_n, s.s.pos.x);  deepest = std::max(deepest, s.obstacle_depth()); }
        std::printf("        (furthest north %.2f m, deepest sink %.3f m; the wall starts at 6 m)\n", max_n, deepest);
        CHECK(max_n < 6.0, "the middle of the drone never reaches the wall");
        CHECK(deepest > 0.0 && deepest < 0.6, "the wall was really touched (a bump), and never sunk into by more than 60 cm");
    }

    { // 6) a tree trunk stops it too
        QuadSim s = make(p, Vec3{0, 0, -3}, Vec3{0, 3, 0}, uh);
        s.obstacles.cyls.push_back({0, 6, 0.4, 6, true});
        double max_e = -1e9;
        for (int i = 0; i < 10000; ++i) { s.step({uh, uh, uh, uh}, DT);  max_e = std::max(max_e, s.s.pos.y); }
        CHECK(max_e < 6.0 - 0.4, "the drone cannot get to the middle of a tree trunk 6 m to the east");
    }

    { // 7) a wind zone pushes a drone that stands in it, and not one outside it
        QuadParams q = p;  q.drag_body_cda = 0.04;  q.drag_rotor = 0.3;
        QuadSim in = make(q, Vec3{0, 0, -10}, Vec3{0, 0, 0}, uh), out = make(q, Vec3{0, 30, -10}, Vec3{0, 0, 0}, uh);
        for (QuadSim* s : {&in, &out}) s->obstacles.zones.push_back({0, 0, 5, 20, Vec3{0, 6, 0}});
        for (int i = 0; i < 2000; ++i) { in.step({uh, uh, uh, uh}, DT);  out.step({uh, uh, uh, uh}, DT); }   // 1 s
        std::printf("        (after 1 s: inside the zone it moves %.3f m/s east, outside %.3f m/s)\n", in.s.vel.y, out.s.vel.y);
        CHECK(in.s.vel.y > 0.2, "inside a 6 m/s east wind column, drag gets the drone moving east");
        CHECK(std::fabs(out.s.vel.y) < 0.02, "outside the column the air is still and the drone stays still");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
