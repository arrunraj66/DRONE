// test_play: hills, rays, gates, sticks, recorder, undo, and the two new things in the physics (a weak motor, ground with height).
#include <cmath>
#include <cstdio>
#include "play_logic.h"
#include "quadsim.h"
#include "rays.h"
#include "check.h"

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
    std::printf("-- hills\n");
    Ground g;
    CHECK(g.height(0, 0) == 0 && g.height(40, 40) == 0, "flat round the start");
    double mx = 0;  for (int n = -300; n <= 300; n += 7) for (int e = -300; e <= 300; e += 7) mx = std::max(mx, std::fabs(g.height(n, e)));
    CHECK(mx > 3 && mx < 1.7 * g.amp_m, "hills further out, no taller than about the set height");
    std::printf("-- rays\n");
    Obstacles o;  o.boxes.push_back({10, 14, -2, 2, 8});  o.cyls.push_back({0, 6, 1, 5});
    CHECK(near(ray_distance(o, nullptr, {0, 0, -3}, {1, 0, 0}, 30), 10, 1e-9), "a building 10 m ahead");
    CHECK(near(ray_distance(o, nullptr, {0, 0, -3}, {0, 1, 0}, 30), 5, 1e-9), "a pillar of radius 1 at 6 m: 5 m to the right");
    CHECK(near(ray_distance(o, nullptr, {0, 0, -3}, {0, 0, 1}, 40), 3, 1e-9), "3 m down to flat ground");
    CHECK(near(ray_distance(o, nullptr, {12, 0, -20}, {0, 0, 1}, 40), 12, 1e-9), "12 m down to the roof");
    CHECK(ray_distance(o, nullptr, {0, 0, -3}, {-1, 0, 0}, 30) < 0 && ray_distance(o, nullptr, {0, 0, -9}, {1, 0, 0}, 30) < 0, "nothing behind, and over the roof");
    const double h = g.height(150, 90);
    CHECK(near(ray_distance(Obstacles{}, &g, {150, 90, -(h + 7)}, {0, 0, 1}, 40), 7, 1e-3), "7 m down to a hillside");
    std::printf("-- gates\n");
    play::Course c;  c.gates = {{5, 0, 3, 0}, {10, 0, 3, 0}};
    auto fly = [&](double n, double e, double ht, double t) { return c.step({n, e, -ht}, t); };
    fly(0, 0, 3, 0);
    CHECK(fly(6, 0, 3, 1) && c.next == 1 && c.running, "through gate 1: the clock starts");
    CHECK(fly(11, 0, 3, 2) && c.next == 0, "through gate 2");
    fly(11, 8, 3, 3);  fly(0, 8, 3, 4);  fly(0, 0, 3, 5);
    CHECK(fly(6, 0, 3, 9) && c.laps == 1 && near(c.best_lap_s, 8, 1e-9), "gate 1 again: one lap, 8 s");
    c.reset();  fly(0, 0, 9, 0);
    CHECK(!fly(6, 0, 9, 1) && !fly(0, 4, 3, 2) && !fly(6, 4, 3, 3), "over the top or past the side does not count");
    std::printf("-- sticks, recorder, undo\n");
    CHECK(play::sticks(0.05, 0.02, -0.08, 0, 0.3, 1).roll == 0 && near(play::sticks(0, 0, 1, -1, 0.3, 1).roll, 0.3, 1e-9) && near(play::sticks(0, 0, 1, -1, 0.3, 1).pitch, -0.3, 1e-9),
          "small movements ignored; stick forward means nose down");
    CHECK(play::sticks(0, -1, 0, 0, 0.3, 1).throttle > 0, "left stick up climbs");
    play::Recorder r;  const double w[4] = {1, 2, 3, 4};
    for (int i = 0; i < 400; ++i) r.add(i / 400.0, {(double)i, 0, 0}, {}, w);
    CHECK(r.f.size() == 50 && near(r.at(0.5)->pos.x, 200, 8), "400 ticks give 50 records, and time finds the place");
    r.add(0.0, {}, {}, w);
    CHECK(r.f.size() == 1, "a restart starts a new recording");
    play::History hi;  hi.see("a");  hi.see("a");  hi.see("b");  hi.see("c");
    CHECK(hi.undo() && hi.now == "b" && hi.undo() && hi.now == "a" && !hi.undo() && hi.redo() && hi.now == "b", "undo twice, redo once");
    std::printf("-- the physics\n");
    QuadParams p{};
    p.mass = 1;  p.kT = 1e-5;  p.kQ = 1e-7;  p.w_max = 1000;  p.tau = 0.03;  p.inertia = {0.01, 0.01, 0.02};
    p.x = {0.15, -0.15, 0.15, -0.15};  p.y = {0.15, -0.15, -0.15, 0.15};  p.spin = {1, 1, -1, -1};
    p.leg_drop_m = 0.1;  p.ground_k = 2000;  p.ground_c = 60;  p.ground_mu = 0.8;
    const double hover = std::sqrt(1 * 9.80665 / 4 / 1e-5) / 1000;
    auto run = [&](double health1) {
        QuadSim q(p);  q.set_health(0, health1);  q.s.pos = {0, 0, -20};  q.set_motor_speed_to(hover);
        for (int i = 0; i < 500; ++i) q.step({hover, hover, hover, hover}, 0.001);
        return q.s;
    };
    CHECK(near(run(1).pos.z, -20, 0.01) && std::fabs(run(1).omega.x) < 1e-6, "healthy motors hover");
    CHECK(run(0.5).pos.z > -19.9 && std::fabs(run(0.5).omega.x) > 0.5, "a half-dead motor: it sinks and rolls");
    QuadSim q(p);  Ground hill;  q.set_ground(&hill);  q.s.pos = {150, 90, -(hill.height(150, 90) + 1.0)};
    for (int i = 0; i < 3000; ++i) q.step({0, 0, 0, 0}, 0.001);
    CHECK(near(-q.s.pos.z, hill.height(150, 90) + 0.1, 0.03), "dropped over a hill, it comes to rest on the hill, not at sea level");
    {   play::PadGate gate;
        CHECK(!gate.allow(0, 0, 0, 0), "gamepad off: ignored");
        gate.use = true;
        CHECK(!gate.allow(0, -1, -1, -1), "stuck sticks: ignored");
        CHECK(gate.allow(0, 0, 0, 0), "seen in the middle");
        CHECK(gate.allow(0, -1, 0, 0), "after that a push counts");
    }
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
