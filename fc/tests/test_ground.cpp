// test_ground: the four feet under the motor arms. Every number checked here can be worked out by hand.
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "quadsim.h"

static const double DT = 0.0005, G = 9.80665;        // 2000 Hz, the rate the viewer runs the physics at

static std::string with_extra(const char* src, const char* name, const char* extra) {
    std::string out_path = std::string("/tmp/test_ground_") + name + ".cfg";
    FILE* in = std::fopen(src, "r");  FILE* out = std::fopen(out_path.c_str(), "w");
    int ch;  while ((ch = std::fgetc(in)) != EOF) std::fputc(ch, out);
    std::fputs("\n", out);  std::fputs(extra, out);  std::fputs("\n", out);
    std::fclose(in);  std::fclose(out);
    return out_path;
}

// let the drone go from this height (middle of the drone, metres) and run for this long
static QuadSim drop(const QuadParams& p, double height_m, double seconds, double u = 0, Vec3 vel = {0, 0, 0}) {
    QuadSim sim(p);
    sim.s.pos = {0, 0, -height_m};
    sim.s.vel = vel;
    sim.set_motor_speed_to(u);
    const int steps = (int)(seconds / DT);
    for (int i = 0; i < steps; ++i) sim.step({u, u, u, u}, DT);
    return sim;
}

int main() {
    std::puts("ground checks");
    Cfg cfg(CFG_PATH);
    const QuadParams base = QuadParams::from_cfg(cfg);
    const double uh = hover_throttle(cfg);
    std::printf("        (file: feet %.3f m below the middle, spring %.0f N/m, damper %.0f N per m/s, grip %.2f)\n",
                base.leg_drop_m, base.ground_k, base.ground_c, base.ground_mu);

    { // 1) the four numbers come from the file, and a negative one is refused
        CHECK(base.leg_drop_m > 0 && base.ground_k > 0 && base.ground_c > 0 && base.ground_mu > 0,
              "the shipped file gives the drone feet and a ground to stand on");
        QuadParams q = QuadParams::from_cfg(Cfg(with_extra(CFG_PATH, "a", "ground.leg_drop_m = 0.2\nground.spring_n_per_m = 3000")));
        CHECK(q.leg_drop_m == 0.2 && q.ground_k == 3000, "the ground lines are read from the file");
        bool refused = false;
        try { QuadParams::from_cfg(Cfg(with_extra(CFG_PATH, "b", "ground.spring_n_per_m = -1"))); } catch (const std::exception&) { refused = true; }
        CHECK(refused, "a negative ground number is refused");
    }
    { // 2) a drone let go just above the ground settles on its feet and stays there
        const double rest = base.leg_drop_m - base.mass * G / (4 * base.ground_k);   // the spring squashes until it holds the weight
        QuadSim sim = drop(base, base.leg_drop_m + 0.3, 5.0);
        const double h = -sim.s.pos.z;
        std::printf("        (resting height: simulated %.4f m, formula %.4f m)\n", h, rest);
        CHECK(std::fabs(h - rest) < 0.001, "it comes to rest on its feet, squashed by weight / (4 x spring)");
        CHECK(std::fabs(sim.s.vel.z) < 0.01, "and it is not still bouncing after 5 s");
        CHECK(std::fabs(sim.accel_body().z + G) < 0.1, "the accelerometer reads about -9.81, the same as hovering: the ground holds the weight");
    }
    { // 3) no feet means no ground: the drone falls straight through, as it did before piece 31
        QuadParams p = base;  p.leg_drop_m = 0;
        QuadSim sim = drop(p, 1.0, 1.0);
        CHECK(-sim.s.pos.z < 0, "with no feet it keeps falling past ground level (older files behave as before)");
    }
    { // 4) friction: a drone sliding sideways on the ground is brought to a stop
        QuadSim sliding = drop(base, base.leg_drop_m, 3.0, 0, {2.0, 0, 0});
        std::printf("        (sideways speed after 3 s: with grip %.4f m/s)\n", sliding.s.vel.x);
        CHECK(std::fabs(sliding.s.vel.x) < 0.05, "a sideways slide is rubbed away by the grip of the feet");
        QuadParams ice = base;  ice.ground_mu = 0;
        QuadSim slipping = drop(ice, base.leg_drop_m, 3.0, 0, {2.0, 0, 0});
        CHECK(slipping.s.vel.x > 1.9, "with no grip at all it keeps sliding");
    }
    { // 5) taking off from the ground: the feet let go and the drone climbs
        QuadSim sim = drop(base, base.leg_drop_m, 2.0, std::min(1.0, uh * 1.5));
        std::printf("        (height after 2 s at 1.5 x hover throttle: %.3f m)\n", -sim.s.pos.z);
        CHECK(-sim.s.pos.z > base.leg_drop_m + 1.0, "at 1.5 x hover throttle it lifts off and climbs more than a metre in 2 s");
        QuadSim held = drop(base, base.leg_drop_m, 2.0, uh * 0.5);
        CHECK(-held.s.pos.z < base.leg_drop_m + 0.001, "at half hover throttle it stays on the ground");
    }
    { // 6) a landing is not a trampoline: a 1 m drop settles instead of bouncing for ever
        QuadSim sim = drop(base, base.leg_drop_m + 1.0, 6.0);
        const double rest = base.leg_drop_m - base.mass * G / (4 * base.ground_k);
        CHECK(std::fabs(-sim.s.pos.z - rest) < 0.002, "after a 1 m drop it ends up resting at the same height");
        CHECK(std::fabs(sim.s.omega.x) < 0.01 && std::fabs(sim.s.omega.y) < 0.01, "and it is not left rocking");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
