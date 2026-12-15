// test_prop: the propeller as a disc (piece 32). Thrust falls when the drone climbs and when the air thins out.
#include <cmath>
#include <cstdio>
#include <string>
#include "atmosphere.h"
#include "check.h"
#include "quadsim.h"

static const double DT = 0.0005, G = 9.80665;

static std::string without_line(const char* src, const char* name, const char* drop) {
    std::string out_path = std::string("/tmp/test_prop_") + name + ".cfg";
    FILE* in = std::fopen(src, "r");  FILE* out = std::fopen(out_path.c_str(), "w");
    char line[512];
    while (std::fgets(line, sizeof line, in)) if (std::string(line).find(drop) == std::string::npos) std::fputs(line, out);
    std::fclose(in);  std::fclose(out);
    return out_path;
}

// fly straight up at throttle u from this height for this long, with no ground and no drag in the way
static QuadSim climb(const QuadParams& in, double height_m, double seconds, double u) {
    QuadParams p = in;  p.leg_drop_m = 0;
    QuadSim sim(p);
    sim.s.pos = {0, 0, -height_m};
    sim.set_motor_speed_to(u);
    const int steps = (int)(seconds / DT);
    for (int i = 0; i < steps; ++i) sim.step({u, u, u, u}, DT);
    return sim;
}

int main() {
    std::puts("propeller disc checks");
    Cfg cfg(CFG_PATH);
    const QuadParams base = QuadParams::from_cfg(cfg);
    const double uh = hover_throttle(cfg);
    const double area = base.prop_area_m2;
    std::printf("        (file: one propeller sweeps %.4f m^2, hover throttle %.3f)\n", area, uh);

    { // 1) the diameter is read, turned into an area, and a file without the line keeps the old model
        CHECK(area > 0, "the shipped file gives the drone propellers of a real size");
        const double d = cfg.num("prop.diameter_m");
        CHECK(std::fabs(area - 3.14159265358979 * (d / 2) * (d / 2)) < 1e-12, "the area is pi x radius squared");
        QuadParams old = QuadParams::from_cfg(Cfg(without_line(CFG_PATH, "nodisc", "prop.diameter_m")));
        CHECK(old.prop_area_m2 == 0, "a file with no propeller line keeps the old kT x w^2 model");
    }
    { // 2) standing still at sea level the new model must give EXACTLY the old answer
        QuadSim sim = climb(base, 0.0, 0.5, uh);
        const Vec3 a = sim.accel_body();
        std::printf("        (hovering at sea level: accelerometer z %.9f)\n", a.z);
        CHECK(std::fabs(a.z + G) < 1e-6, "hovering at sea level still reads -9.81: the new formula matches the old one");
    }
    { // 3) climbing costs thrust. At full throttle the climb must settle instead of speeding up for ever.
        //    It settles where 4 x thrust = weight, i.e. 4 (kT w^2 - 1/2 rho A v^2) = m g.
        QuadParams p = base;
        const double v_settle = std::sqrt((4 * p.kT * p.w_max * p.w_max - p.mass * G) / (4 * 0.5 * 1.225 * area));
        QuadSim sim = climb(p, 0.0, 20.0, 1.0);
        const double v = -sim.s.vel.z;
        std::printf("        (full throttle climb after 20 s: simulated %.2f m/s, formula %.2f m/s at sea level)\n", v, v_settle);
        CHECK(v < v_settle * 1.02, "the climb settles instead of speeding up for ever");
        CHECK(v > v_settle * 0.80, "and it does get close to the speed the formula predicts");
        QuadParams old = p;  old.prop_area_m2 = 0;
        QuadSim runaway = climb(old, 0.0, 20.0, 1.0);
        std::printf("        (same climb with the old model: %.2f m/s, still speeding up)\n", -runaway.s.vel.z);
        CHECK(-runaway.s.vel.z > v * 3, "the old model just keeps speeding up, which is what we are fixing");
    }
    { // 4) thinner air higher up: the same throttle holds less, so the drone sinks
        QuadSim low  = climb(base, 0.0,    3.0, uh);
        QuadSim high = climb(base, 3000.0, 3.0, uh);
        const double rho_high = atmosphere::density_at(3000.0);
        std::printf("        (air at 3000 m: %.4f kg/m3, %.0f%% of sea level. Height lost in 3 s: %.3f m)\n",
                    rho_high, 100 * rho_high / 1.225, (-low.s.pos.z) - (-high.s.pos.z - 3000.0));
        CHECK(rho_high < 1.225 * 0.95, "the standard atmosphere makes the air thinner at 3000 m");
        CHECK(-high.s.pos.z - 3000.0 < -low.s.pos.z - 0.05, "at 3000 m the same throttle no longer holds the drone up");
    }
    { // 5) a propeller never pulls: diving faster than it can throw air gives zero thrust, not negative
        QuadParams p = base;  p.leg_drop_m = 0;
        QuadSim sim(p);
        sim.s.vel = {0, 0, -200};                        // 200 m/s straight up, far beyond anything the propellers can do
        sim.set_motor_speed_to(1.0);
        sim.step({1, 1, 1, 1}, DT);
        CHECK(sim.accel_body().z > -0.001, "climbing far too fast gives no thrust at all, never a pull downwards");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
