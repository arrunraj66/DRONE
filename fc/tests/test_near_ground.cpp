// test_near_ground: ground effect and the propellers' own gyroscope (piece 36).
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "quadsim.h"

static const double DT = 0.0005, G = 9.80665, PI = 3.14159265358979;

static std::string with_extra(const char* src, const char* name, const char* extra) {
    std::string out_path = std::string("/tmp/test_near_ground_") + name + ".cfg";
    FILE* in = std::fopen(src, "r");  FILE* out = std::fopen(out_path.c_str(), "w");
    int ch;  while ((ch = std::fgetc(in)) != EOF) std::fputc(ch, out);
    std::fputs("\n", out);  std::fputs(extra, out);  std::fputs("\n", out);
    std::fclose(in);  std::fclose(out);
    return out_path;
}

// how far the drone moves in `seconds` when held at throttle u, starting at `height` and standing still
static double drift(const QuadParams& in, double height, double seconds, double u) {
    QuadParams p = in;  p.leg_drop_m = 0;
    QuadSim sim(p);
    sim.s.pos = {0, 0, -height};
    sim.set_motor_speed_to(u);
    const int steps = (int)(seconds / DT);
    for (int i = 0; i < steps; ++i) sim.step({u, u, u, u}, DT);
    return (-sim.s.pos.z) - height;
}

int main() {
    std::puts("ground effect and propeller gyroscope checks");
    Cfg cfg(CFG_PATH);
    const QuadParams base = QuadParams::from_cfg(cfg);
    const double uh = hover_throttle(cfg);
    const double radius = std::sqrt(base.prop_area_m2 / PI);
    std::printf("        (file: propeller radius %.3f m, one propeller's inertia %.6f kg m2, ground effect %s)\n",
                radius, base.prop_inertia, base.ground_effect ? "ON" : "off");

    { // 1) the two new lines are read, and the shipped file has the gyroscope on and ground effect off
        CHECK(base.prop_inertia > 0, "the shipped file gives the propellers some inertia");
        CHECK(!base.ground_effect, "and leaves ground effect off, because it changes what a hover throttle means");
        QuadParams on = QuadParams::from_cfg(Cfg(with_extra(CFG_PATH, "on", "ground.effect = 1")));
        CHECK(on.ground_effect, "setting ground.effect to 1 switches it on");
        bool refused = false;
        try { QuadParams::from_cfg(Cfg(with_extra(CFG_PATH, "neg", "prop.inertia_kgm2 = -1"))); } catch (const std::exception&) { refused = true; }
        CHECK(refused, "a negative propeller inertia is refused");
    }
    { // 2) the gyroscope cancels itself at a steady hover: two propellers each way, all at the same speed
        QuadParams p = base;  p.leg_drop_m = 0;
        QuadParams none = p;  none.prop_inertia = 0;
        QuadSim withJ(p), withoutJ(none);
        withJ.s.omega = withoutJ.s.omega = {1.5, 0, 0};         // rolling hard
        withJ.set_motor_speed_to(uh);  withoutJ.set_motor_speed_to(uh);
        for (int i = 0; i < 200; ++i) { withJ.step({uh, uh, uh, uh}, DT);  withoutJ.step({uh, uh, uh, uh}, DT); }
        std::printf("        (rolling at 1.5 rad/s with all four propellers at hover speed: pitch rate %.3e vs %.3e)\n",
                    withJ.s.omega.y, withoutJ.s.omega.y);
        CHECK(std::fabs(withJ.s.omega.y - withoutJ.s.omega.y) < 1e-9,
              "with all four propellers at the same speed the gyroscopes cancel and nothing changes");
    }
    { // 3) make the speeds uneven (as a yaw command does) and rolling now makes the drone PITCH.
        //    Twist = -(body rate) x (stored momentum), so a roll rate about x gives a torque about y.
        QuadParams p = base;  p.leg_drop_m = 0;
        QuadSim sim(p);
        const double fast = 0.6 * p.w_max, slow = 0.3 * p.w_max;
        for (int i = 0; i < 4; ++i) sim.s.motor_w[i] = p.spin[i] > 0 ? fast : slow;    // one pair faster: a yaw command
        double hz = 0;
        for (int i = 0; i < 4; ++i) hz += p.spin[i] * sim.s.motor_w[i];
        hz *= p.prop_inertia;
        const double roll_rate = 2.0;
        sim.s.omega = {roll_rate, 0, 0};
        const double expect = roll_rate * hz / p.inertia.y;                             // rad/s^2 of pitch
        const double before = sim.s.omega.y;
        sim.step({0.6, 0.6, 0.6, 0.6}, DT);
        const double got = (sim.s.omega.y - before) / DT;
        std::printf("        (stored momentum %.5f N m s: rolling at 2 rad/s pitches at %.4f rad/s2, formula %.4f)\n", hz, got, expect);
        CHECK(hz > 0, "with one pair spinning faster there really is some momentum stored");
        CHECK(std::fabs(got - expect) / std::fabs(expect) < 0.05, "and rolling turns it into a pitch, the size the formula says");
    }
    { // 4) ground effect: off, sitting low down does nothing. On, the same throttle lifts the drone.
        const double off_low = drift(base, 0.6 * radius, 1.0, uh);
        std::printf("        (1 s at hover throttle, 0.6 radii above the ground: %.4f m with the effect off)\n", off_low);
        CHECK(std::fabs(off_low) < 0.01, "with ground effect off, being low down makes no difference at all");
        QuadParams on = QuadParams::from_cfg(Cfg(with_extra(CFG_PATH, "on2", "ground.effect = 1")));
        const double low = drift(on, 0.6 * radius, 1.0, uh), high = drift(on, 20.0, 1.0, uh);
        std::printf("        (same second with it on: %.4f m down low, %.4f m at 20 m up)\n", low, high);
        CHECK(low > 0.05, "with it on, the same throttle lifts the drone off the ground");
        CHECK(std::fabs(high) < 0.02, "and high up it changes nothing, which is the point of the formula");
    }
    { // 5) the gain matches the usual formula, and is capped instead of running away at zero height
        QuadParams on = QuadParams::from_cfg(Cfg(with_extra(CFG_PATH, "on3", "ground.effect = 1")));
        auto gain_at = [&](double z) {                       // measured: how much more it accelerates upward
            QuadParams p = on;  p.leg_drop_m = 0;
            QuadSim sim(p);
            sim.s.pos = {0, 0, -z};
            sim.set_motor_speed_to(uh);
            sim.step({uh, uh, uh, uh}, DT);
            return 1 + (-sim.accel_body().z - G) / G;        // 1 = exactly holding its weight
        };
        for (double zr : {1.0, 1.5, 2.5}) {
            const double z = zr * radius, k = radius / (4 * z), formula = 1.0 / (1 - k * k);
            std::printf("        (at %.1f radii up: measured gain %.4f, formula %.4f)\n", zr, gain_at(z), formula);
            CHECK(std::fabs(gain_at(z) - formula) < 0.01, "the lift near the ground follows 1 / (1 - (R/4z)^2)");
        }
        const double touching = gain_at(0.001);
        std::printf("        (sitting on the ground the gain is capped at %.2f, not infinity)\n", touching);
        CHECK(touching > 1.2 && touching < 1.45, "right down on the ground the formula is capped instead of running away");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
