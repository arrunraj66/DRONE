// test_drag: the three kinds of air drag, each checked against a formula you can work out by hand.
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "quadsim.h"

static const double DT = 0.001, G = 9.80665, RHO = 1.225;

static std::string with_extra(const char* src, const char* name, const char* extra) {
    std::string out_path = std::string("/tmp/test_drag_") + name + ".cfg";
    FILE* in = std::fopen(src, "r");  FILE* out = std::fopen(out_path.c_str(), "w");
    int ch;  while ((ch = std::fgetc(in)) != EOF) std::fputc(ch, out);
    std::fputs("\n", out);  std::fputs(extra, out);  std::fputs("\n", out);
    std::fclose(in);  std::fclose(out);
    return out_path;
}

int main() {
    std::puts("air drag checks");
    Cfg cfg(CFG_PATH);
    QuadParams base = QuadParams::from_cfg(cfg);
    base.leg_drop_m = 0;                              // this test flies in free space: no feet, no ground (piece 31)
    const double uh = hover_throttle(cfg);

    { // 1) the three numbers are read from the file (and are 0 when the lines are missing)
        QuadParams q = QuadParams::from_cfg(Cfg(with_extra(CFG_PATH, "a", "drag.body_cda_m2 = 0.05\ndrag.rotor_n_per_ms = 0.3\ndrag.rot_nms_per_rad = 0.004")));
        CHECK(q.drag_body_cda == 0.05 && q.drag_rotor == 0.3 && q.drag_rot == 0.004, "the three drag lines are read from the file");
        CHECK(base.drag_body_cda == 0 && base.drag_rotor == 0 && base.drag_rot == 0, "the shipped file has them at 0 (no drag until you choose)");
        bool refused = false;
        try { QuadParams::from_cfg(Cfg(with_extra(CFG_PATH, "b", "drag.body_cda_m2 = -1"))); } catch (const std::exception&) { refused = true; }
        CHECK(refused, "a negative drag number is refused");
    }
    { // 2) body drag: a free fall stops speeding up at v = sqrt(2 m g / (rho CdA)), and then the accelerometer reads like hovering
        QuadParams p = base;  p.drag_body_cda = 0.05;
        const double vt = std::sqrt(2 * p.mass * G / (RHO * p.drag_body_cda));
        QuadSim sim(p);
        for (int i = 0; i < 60000; ++i) sim.step({0, 0, 0}, DT);                    // 60 s, motors off
        std::printf("        (terminal speed: simulated %.3f m/s, formula %.3f m/s)\n", sim.s.vel.z, vt);
        CHECK(std::fabs(sim.s.vel.z - vt) / vt < 0.01, "free fall reaches the terminal speed sqrt(2 m g / (rho CdA)) within 1%");
        CHECK(std::fabs(sim.accel_body().z + G) < 0.05, "at terminal speed the accelerometer reads about -9.81 (drag holds the weight, like a hover)");
        QuadSim free_fall(base);
        for (int i = 0; i < 1000; ++i) free_fall.step({0, 0, 0}, DT);
        QuadSim dragged(p);
        for (int i = 0; i < 1000; ++i) dragged.step({0, 0, 0}, DT);
        CHECK(dragged.s.vel.z < free_fall.s.vel.z, "with drag the fall is slower than without");
    }
    { // 3) propeller drag: a hovering drone moving sideways slows down by v(t) = v0 * exp(-k * u * t / m)
        QuadParams p = base;  p.drag_rotor = 0.3;
        QuadSim sim(p);  sim.set_motor_speed_to(uh);  sim.s.vel = {5, 0, 0};
        for (int i = 0; i < 2000; ++i) sim.step({uh, uh, uh, uh}, DT);               // 2 s
        const double expect = 5.0 * std::exp(-p.drag_rotor * uh * 2.0 / p.mass);
        std::printf("        (speed after 2 s: simulated %.4f m/s, formula %.4f m/s)\n", sim.s.vel.x, expect);
        CHECK(std::fabs(sim.s.vel.x - expect) / expect < 0.01, "sideways speed fades like exp(-k u t / m) within 1%");
        CHECK(std::fabs(sim.s.vel.z) < 0.01, "...and the hover height is not disturbed");
    }
    { // 4) turning drag: a body turning about z at 2 rad/s slows down by w(t) = w0 * exp(-c t / Izz)
        QuadParams p = base;  p.drag_rot = 0.01;
        QuadSim sim(p);  sim.set_motor_speed_to(uh);  sim.s.omega = {0, 0, 2.0};
        for (int i = 0; i < 1000; ++i) sim.step({uh, uh, uh, uh}, DT);               // 1 s
        const double expect = 2.0 * std::exp(-p.drag_rot * 1.0 / p.inertia.z);
        std::printf("        (turn rate after 1 s: simulated %.4f rad/s, formula %.4f rad/s)\n", sim.s.omega.z, expect);
        CHECK(std::fabs(sim.s.omega.z - expect) / expect < 0.01, "turn rate fades like exp(-c t / Izz) within 1%");
    }
    { // 5) zero drag changes nothing
        QuadSim a(base), b(base);  a.set_motor_speed_to(uh);  b.set_motor_speed_to(uh);
        a.s.vel = {3, 1, 0};  b.s.vel = {3, 1, 0};
        for (int i = 0; i < 1000; ++i) { a.step({uh + 0.02, uh, uh, uh}, DT);  b.step({uh + 0.02, uh, uh, uh}, DT); }
        CHECK(a.s.pos.x == b.s.pos.x && a.s.omega.x == b.s.omega.x, "two runs with no drag agree exactly (nothing random, nothing added)");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
