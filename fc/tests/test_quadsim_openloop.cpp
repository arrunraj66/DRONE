#include "check.h"
#include "quadsim.h"

static const double DT = 0.001;                         // 1 kHz physics

int main() {
    std::puts("quadsim open-loop checks");
    Cfg cfg(CFG_PATH);
    QuadParams p = QuadParams::from_cfg(cfg);
    p.leg_drop_m = 0;                              // this test flies in free space: no feet, no ground (piece 31)
    double uh = hover_throttle(cfg);

    { // 1) hover: motors at hover throttle must hold height
        QuadSim sim(p);  sim.set_motor_speed_to(uh);
        for (int i = 0; i < 5000; ++i) sim.step({uh, uh, uh, uh}, DT);
        CHECK(std::fabs(sim.s.pos.z) < 0.01, "hover throttle holds height within 0.01 m for 5 s");
        Vec3 a = sim.accel_body();
        CHECK(std::fabs(a.z + 9.80665) < 1e-6 && std::fabs(a.x) < 1e-9, "hovering accelerometer reads (0, 0, -9.81)");
    }
    { // 2) free fall: z = 1/2 g t^2
        QuadSim sim(p);
        for (int i = 0; i < 1000; ++i) sim.step({0, 0, 0}, DT);
        double expect = 0.5 * 9.80665 * 1.0 * 1.0;
        CHECK(std::fabs(sim.s.pos.z - expect) / expect < 0.001, "free fall for 1 s matches 1/2 g t^2 within 0.1%");
    }
    // motor order from the calculator: 0 front_right, 1 rear_left, 2 front_left, 3 rear_right
    { // 3) more thrust on the front motors -> nose up, and no roll or yaw
        QuadSim sim(p);  sim.set_motor_speed_to(uh);
        for (int i = 0; i < 100; ++i) sim.step({uh+0.05, uh-0.05, uh+0.05, uh-0.05}, DT);
        Euler e = to_euler(sim.s.q);
        CHECK(e.pitch > 0.01, "extra front thrust -> pitch goes positive (nose up)");
        CHECK(std::fabs(e.roll) < 1e-6 && std::fabs(e.yaw) < 1e-6, "...with no roll and no yaw");
    }
    { // 4) more thrust on the right motors -> rolls LEFT (negative roll)
        QuadSim sim(p);  sim.set_motor_speed_to(uh);
        for (int i = 0; i < 100; ++i) sim.step({uh+0.05, uh-0.05, uh-0.05, uh+0.05}, DT);
        CHECK(to_euler(sim.s.q).roll < -0.01, "extra right thrust -> roll goes negative (left side down)");
    }
    { // 5) more speed on the CCW motors -> body twists nose-right (positive yaw)
        QuadSim sim(p);  sim.set_motor_speed_to(uh);
        for (int i = 0; i < 100; ++i) sim.step({uh+0.05, uh+0.05, uh-0.05, uh-0.05}, DT);
        Euler e = to_euler(sim.s.q);
        CHECK(e.yaw > 0.001, "extra CCW-motor speed -> yaw goes positive (nose right)");
        CHECK(std::fabs(e.roll) < 1e-6 && std::fabs(e.pitch) < 1e-6, "...with no roll and no pitch");
    }
    { // 6) quaternion stays length 1 after a long wild run
        QuadSim sim(p);  sim.set_motor_speed_to(uh);
        for (int i = 0; i < 20000; ++i) sim.step({uh+0.1, uh-0.05, uh+0.02, uh-0.07}, DT);
        Quat q = sim.s.q;
        CHECK(std::fabs(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z - 1) < 1e-12, "quaternion length stays 1 over 20 s");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
