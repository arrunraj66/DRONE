// test_vibration: the shaking against numbers worked out by hand.
#include <cmath>
#include <cstdio>
#include "../sim/quadsim/vibration.h"
#include "flight.h"
#include "lockstep.h"
#include "run_setup.h"
#include "check.h"

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
    QuadParams p{};
    p.mass = 2.0;  p.inertia = {0.02, 0.02, 0.04};  p.x = {0.18, -0.18, 0.18, -0.18};  p.y = {0.18, -0.18, -0.18, 0.18};  p.spin = {1, 1, -1, -1};
    const std::array<double, 4> one{500, 0, 0, 0};                        // only motor 1 turns, 500 rad/s
    auto peak = [&](const VibParams& v, const std::array<double, 4>& w, Vec3& a_max, Vec3& g_max) {
        Vibration vib;  a_max = {};  g_max = {};
        for (int i = 0; i < 40000; ++i) {
            Vec3 a{}, g{};  vib.add(v, p, w, 0.0001, a, g);
            if (i < 10000) continue;                                    // let the 10 Hz filter settle
            a_max = {std::max(a_max.x, std::fabs(a.x)), std::max(a_max.y, std::fabs(a.y)), std::max(a_max.z, std::fabs(a.z))};
            g_max = {std::max(g_max.x, std::fabs(g.x)), std::max(g_max.y, std::fabs(g.y)), std::max(g_max.z, std::fabs(g.z))};
        }
    };
    Vec3 a, g;
    std::printf("-- 2 g.mm on one motor at 500 rad/s: force 0.5 N, on 2 kg\n");
    peak({2, 0, 0.05}, one, a, g);
    CHECK(near(a.x, 0.25, 0.005) && near(a.y, 0.25, 0.005) && near(a.z, 0.25, 0.005), "0.25 m/s^2 on each axis");
    CHECK(near(g.x, 0.5 * 0.18 / (0.02 * 500), 1e-4) && near(g.y, g.x, 1e-4), "roll and pitch rate 0.009 rad/s");
    std::printf("-- the arm\n");
    CHECK(near(arm_gain(75, 75, 0.05), 10, 1e-9) && near(arm_gain(0.001, 75, 0.05), 1, 1e-4) && arm_gain(300, 75, 0.05) < 0.1 && arm_gain(80, 0, 0.05) == 1,
          "10 times at its own rhythm, 1 when slow, small when fast, 1 if unknown");
    peak({2, 500 / (2 * 3.14159265358979323846), 0.05}, one, a, g);
    CHECK(near(a.z, 2.5, 0.03) && near(a.x, 0.25, 0.005), "on resonance the up-down shaking is 10 times bigger, the sideways one is not");
    std::printf("-- nothing to shake\n");
    peak({0, 75, 0.05}, {500, 500, 500, 500}, a, g);
    CHECK(a.z == 0 && g.x == 0, "balanced motors add nothing");
    peak({2, 75, 0.05}, {0, 0, 0, 0}, a, g);
    CHECK(a.z == 0 && g.x == 0, "stopped motors add nothing");
    std::printf("-- the flight code hovering on a shaking drone, shaking from the very first instant\n");
    {
        Cfg cfg(CFG_PATH), sim(SIM_CFG_PATH);
        const QuadParams qp = QuadParams::from_vehicle_cfg(cfg);
        RunSetup rs = RunSetup::from_cfgs(cfg, sim);  rs.sensors = SensorParams{};
        Params fp;  fp.hover_throttle = hover_throttle(qp, 3.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
        fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;
        HalSim hal(qp, rs);
        hal.vib.unbalance_gmm = 20;  hal.vib.arm_hz = 75;
        hal.sim().set_motor_speed_to(fp.hover_throttle);  hal.sim().s.pos = {0, 0, -3.0};
        MotorCommand mc;  for (auto& m : mc.u) m = fp.hover_throttle;  hal.write_motors(mc);
        Flight f(fp);
        double worst = 0;
        for (int k = 0; k < 10 * 400; ++k) {
            f.set_attitude_target(fp.hover_throttle, 0, 0, 0);
            hal.tick();  f.step(hal);
            const Euler e = to_euler(hal.sim().s.q);
            worst = std::max(worst, std::hypot(e.roll, e.pitch) * 57.29578);
        }
        CHECK(worst < 1.0, "even with 20 g.mm the drone stays within 1 degree of level for 10 s");
    }
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
