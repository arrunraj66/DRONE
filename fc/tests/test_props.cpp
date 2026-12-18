// test_props: movable things (piece 49): their text file, their movement maths, how they become solid blocks, and what a MOVING block does to the drone.
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "props.h"
#include "quadsim.h"

static const double DT = 0.0005;                       // 2000 Hz, the rate the viewer runs the physics at

static QuadSim make(const QuadParams& p, Vec3 pos, Vec3 vel, double u) {
    QuadSim sim(p);
    sim.s.pos = pos;  sim.s.vel = vel;
    sim.set_motor_speed_to(u);
    return sim;
}

int main() {
    std::puts("props checks");
    Cfg cfg(CFG_PATH);
    QuadParams p = QuadParams::from_cfg(cfg);
    const double uh = hover_throttle(cfg);

    { // 1) the text file: write, read back, and refuse mistakes naming the line
        std::vector<Prop> ps(3);
        ps[0].kind = PropKind::Box;  ps[0].place(10, -4);  ps[0].a = 2;  ps[0].b = 3;  ps[0].h = 1.5;
        ps[1].kind = PropKind::Pad;  ps[1].place(0, 8);  ps[1].a = 1.2;  ps[1].solid = false;  ps[1].motion = PropMotion::Circle;  ps[1].reach = 6;  ps[1].period = 30;
        ps[2].kind = PropKind::Cyl;  ps[2].place(-3, 3);  ps[2].a = 0.5;  ps[2].h = 0.4;  ps[2].motion = PropMotion::Driven;  ps[2].dir = 1.5707963267948966;  ps[2].speed_max = 2;
        const std::vector<Prop> back = props_from_text(props_to_text(ps));
        CHECK(back.size() == 3 && back[0].kind == PropKind::Box && back[0].a == 2 && back[0].b == 3 && back[0].h == 1.5 && back[0].cn == 10 && back[0].ce == -4, "a block survives write and read");
        CHECK(back[1].kind == PropKind::Pad && !back[1].solid && back[1].motion == PropMotion::Circle && back[1].reach == 6 && back[1].period == 30, "a moving pad survives write and read");
        CHECK(back[2].motion == PropMotion::Driven && std::fabs(back[2].dir - 1.5707963267948966) < 1e-9 && back[2].speed_max == 2, "a rover and its heading survive write and read");
        bool threw = false;
        try { props_from_text("\nprop box 1 0 0 1 1\n"); } catch (const std::exception& e) { threw = std::string(e.what()).find("line 2") != std::string::npos; }
        CHECK(threw, "a line with missing numbers is refused, naming the line");
        threw = false;
        try { props_from_text("prop sphere 1 0 0 1 1 1 still 5 20 0 3\n"); } catch (const std::exception& e) { threw = std::string(e.what()).find("sphere") != std::string::npos; }
        CHECK(threw, "an unknown kind is refused, naming it");
    }

    { // 2) the movement maths
        Prop c;  c.motion = PropMotion::Circle;  c.place(0, 0);  c.reach = 5;  c.period = 20;
        for (int i = 0; i < 10000; ++i) c.update(0.0005, 0, 0);                 // 5 s = a quarter lap
        CHECK(std::fabs(c.n - 0) < 1e-6 && std::fabs(c.e - 5) < 1e-6, "a circle of radius 5 and a lap of 20 s: after 5 s it is due east of the centre");
        const double expect_speed = 6.283185307179586 * 5 / 20;
        CHECK(std::fabs(std::hypot(c.vn, c.ve) - expect_speed) < 1e-6 && c.vn < 0, "its speed is 2 pi r / T = 1.571 m/s, heading south there");
        Prop l;  l.motion = PropMotion::Line;  l.place(10, 10);  l.reach = 4;  l.period = 8;  l.dir = 0;
        for (int i = 0; i < 4000; ++i) l.update(0.0005, 0, 0);                  // 2 s = a quarter swing
        CHECK(std::fabs(l.n - 14) < 1e-6 && std::fabs(l.e - 10) < 1e-6 && std::fabs(l.vn) < 1e-6, "a line swing of 4 m either side: after a quarter swing it is at the end, standing still for a moment");
        Prop r;  r.motion = PropMotion::Driven;  r.place(0, 0);  r.speed_max = 3;
        for (int i = 0; i < 4000; ++i) r.update(0.0005, 1, 0);                  // 2 s flat out: 1 s to reach 3 m/s (3 m/s^2) covers 1.5 m, then 1 s at 3 m/s
        std::printf("        (the rover after 2 s: %.3f m north at %.2f m/s)\n", r.n, r.vn);
        CHECK(std::fabs(r.n - 4.5) < 0.01 && std::fabs(r.vn - 3) < 1e-9, "a driven rover: 1.5 m while speeding up plus 3 m at full speed = 4.5 m");
        Prop t;  t.motion = PropMotion::Driven;  t.place(0, 0);
        for (int i = 0; i < 2000; ++i) t.update(0.0005, 0, 1);                  // 1 s turning right at 1.2 rad/s
        CHECK(std::fabs(t.dir - 1.2) < 1e-9 && std::fabs(t.n) < 1e-12, "turning right for 1 s turns the heading by 1.2 rad, and does not move a rover that is not driven forward");
        Prop s;  s.motion = PropMotion::Still;  s.place(7, 7);  s.update(1.0, 1, 1);
        CHECK(s.n == 7 && s.e == 7 && s.vn == 0, "a still prop ignores the hand controls");
    }

    { // 3) which props become solid blocks for the simulator
        std::vector<Prop> ps(3);
        ps[0].kind = PropKind::Box;  ps[0].place(10, 0);  ps[0].a = 2;  ps[0].b = 4;  ps[0].h = 3;  ps[0].vn = 1.5;
        ps[1].kind = PropKind::Pad;  ps[1].place(0, 0);
        ps[2].kind = PropKind::Pole;  ps[2].place(1, 1);  ps[2].a = 0.05;  ps[2].h = 5;  ps[2].solid = false;
        Obstacles o;  props_to_obstacles(ps, o);
        CHECK(o.boxes.size() == 1 && o.cyls.empty(), "only the solid block is handed over (a pad is flat, a non-solid pole is a picture)");
        CHECK(o.boxes[0].n0 == 9 && o.boxes[0].n1 == 11 && o.boxes[0].e0 == -2 && o.boxes[0].e1 == 2 && o.boxes[0].h == 3 && o.boxes[0].vel.x == 1.5, "its sides are middle +- half the size, and it carries its speed");
    }

    { // 4) a moving roof carries a drone that stands on it
        QuadSim s = make(p, Vec3{0, 0, -1.4}, Vec3{0, 0, 0}, 0);            // just above a box with its roof at 1 m
        Box roof{-4, 4, -4, 4, 1.0};  roof.vel = Vec3{0, 1.0, 0};            // 8 m x 8 m, sliding east at 1 m/s
        double t = 0;
        for (int i = 0; i < 8000; ++i) {                                     // 4 s
            s.obstacles.boxes.clear();
            Box b = roof;  b.e0 += roof.vel.y * t;  b.e1 += roof.vel.y * t;  s.obstacles.boxes.push_back(b);
            s.step({0, 0, 0, 0}, DT);  t += DT;
        }
        std::printf("        (on the moving roof after 4 s: it moves %.2f m/s east, is %.2f m east of where it started, height %.3f m)\n", s.s.vel.y, s.s.pos.y, -s.s.pos.z);
        CHECK(std::fabs(s.s.vel.y - 1.0) < 0.15, "friction takes it up to the roof's speed (1 m/s east)");
        CHECK(s.s.pos.y > 2.0 && -s.s.pos.z > 1.0 + p.leg_drop_m - 0.03, "it has really been carried along (more than 2 m east) and still stands on the roof");
    }

    { // 5) a moving wall pushes a drone that is in its way, and the drone never ends up inside it
        QuadSim s = make(p, Vec3{0, 0, -3}, Vec3{0, 0, 0}, uh);              // hovering at the origin
        Box wall{3.0, 4.0, -20, 20, 30};  wall.vel = Vec3{-1.0, 0, 0};       // a wall 3 m north, coming south at 1 m/s
        double t = 0, worst_gap = -1e9;
        for (int i = 0; i < 10000; ++i) {                                    // 5 s: the wall has gone 5 m south, so it must have pushed the drone out of its way
            s.obstacles.boxes.clear();
            Box b = wall;  b.n0 += wall.vel.x * t;  b.n1 += wall.vel.x * t;  s.obstacles.boxes.push_back(b);
            s.step({uh, uh, uh, uh}, DT);  t += DT;
            worst_gap = std::max(worst_gap, s.s.pos.x - (wall.n0 + wall.vel.x * t));    // > 0 would mean the middle of the drone is past the wall's face
        }
        std::printf("        (after 5 s the drone is at north %.2f m (it started at 0), moving %.2f m/s north; closest it got to the wall face: %.2f m)\n", s.s.pos.x, s.s.vel.x, -worst_gap);
        CHECK(s.s.pos.x < -1.0, "the wall pushed the drone south by more than 1 m");
        CHECK(worst_gap < 0.0, "the middle of the drone never got through the wall's face");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
