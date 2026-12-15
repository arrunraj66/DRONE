// test_takeoff: the drone flies itself up, holds a height, and lands (piece 38). No hand on the throttle.
#include <cmath>
#include <cstdio>
#include "check.h"
#include "cfg.h"
#include "flight.h"
#include "hal_sim.h"
#include "run_setup.h"

// Fly for `seconds`, holding level, and report what happened. The drone starts ON ITS FEET on the ground.
struct Flew {
    double peak_m = 0, final_m = 0, worst_hold = 0, touchdown_mps = 0;
    bool landed = false, armed_at_end = true;
    double time_to_height = -1;
};
static Flew run(Flight& f, HalSim& hal, double seconds, double hold_target = -1) {
    Flew r;
    const int ticks = (int)(seconds * 400);
    double prev_h = 0;
    for (int k = 0; k < ticks; ++k) {
        f.set_attitude_target(0, 0, 0, 0);        // hold level; the throttle argument is ignored once flying itself
        hal.tick();
        f.step(hal);
        const double h = -hal.sim().s.pos.z, v = -hal.sim().s.vel.z;
        r.peak_m = std::fmax(r.peak_m, h);
        if (hold_target > 0 && k > ticks / 2) r.worst_hold = std::fmax(r.worst_hold, std::fabs(h - hold_target));
        if (hold_target > 0 && r.time_to_height < 0 && h >= hold_target - 0.15) r.time_to_height = k / 400.0;
        if (prev_h > 0.02 && h <= 0.13 && !r.landed) { r.landed = true;  r.touchdown_mps = -v; }
        prev_h = h;
        r.final_m = h;
    }
    r.armed_at_end = f.armed();
    return r;
}

static void start_on_the_ground(HalSim& hal, const QuadParams& qp) {
    hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};   // resting on its feet
    hal.sim().set_motor_speed_to(0);
}

int main() {
    std::puts("takeoff, hold and land checks");
    const Cfg cfg(CFG_PATH);
    const QuadParams qp = QuadParams::from_cfg(cfg);              // feet and ground ON: it must really land
    const RunSetup rs = RunSetup::from_cfgs(cfg, Cfg(SIM_CFG_PATH));
    Params fp;
    fp.hover_throttle = hover_throttle(cfg, 2.0);
    fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;                  // the gyro-only estimator the viewer uses

    { // 1) disarmed, the motors do not turn, whatever anyone asks for
        HalSim hal(qp, rs);  start_on_the_ground(hal, qp);
        Params p = fp;  p.start_armed = false;
        Flight f(p);
        CHECK(!f.armed(), "a flight controller told to start disarmed is disarmed");
        Flew r = run(f, hal, 2.0);
        std::printf("        (2 s disarmed: height %.4f m)\n", r.final_m);
        CHECK(r.peak_m < qp.leg_drop_m + 0.01, "disarmed, it stays on the ground no matter what it is told");
    }
    { // 2) take off to 5 m and hold there
        HalSim hal(qp, rs);  start_on_the_ground(hal, qp);
        Flight f(fp);
        f.takeoff_to(5.0);
        Flew r = run(f, hal, 14.0, 5.0);
        std::printf("        (takeoff to 5 m: reached it after %.1f s, peak %.2f m, settled %.3f m, worst %.3f m off)\n",
                    r.time_to_height, r.peak_m, r.final_m, r.worst_hold);
        CHECK(r.time_to_height > 0 && r.time_to_height < 8.0, "it reaches 5 m, and within 8 seconds");
        CHECK(r.peak_m < 5.8, "without shooting far past it");
        CHECK(r.worst_hold < 0.35, "and then holds 5 m to within 35 cm for the rest of the flight");
        CHECK(f.mode() == Flight::Mode::Hold, "having arrived, it switches from taking off to holding");
    }
    { // 3) move the target while it is up there
        HalSim hal(qp, rs);  start_on_the_ground(hal, qp);
        Flight f(fp);
        f.takeoff_to(3.0);
        run(f, hal, 10.0);
        f.hold_height(8.0);
        Flew r = run(f, hal, 12.0, 8.0);
        std::printf("        (asked to go from 3 m to 8 m: settled %.3f m, worst %.3f m off)\n", r.final_m, r.worst_hold);
        CHECK(r.worst_hold < 0.35, "told to go to a new height, it goes there and holds it");
    }
    { // 4) land: gently, and disarm itself once it is down
        HalSim hal(qp, rs);  start_on_the_ground(hal, qp);
        Flight f(fp);
        f.takeoff_to(4.0);
        run(f, hal, 12.0);
        f.land();
        Flew r = run(f, hal, 20.0);
        std::printf("        (land from 4 m: touched down at %.2f m/s, ended at %.3f m, armed = %s)\n",
                    r.touchdown_mps, r.final_m, r.armed_at_end ? "yes" : "no");
        CHECK(r.landed, "it comes back down and touches the ground");
        CHECK(r.touchdown_mps < 1.2, "gently: under 1.2 m/s when it touches");
        CHECK(!r.armed_at_end && f.mode() == Flight::Mode::Landed, "and it notices it has landed and disarms itself");
        CHECK(r.final_m < qp.leg_drop_m + 0.02, "it is left sitting on its feet, not hovering just above them");
    }
    { // 5) it holds a height even when the hover throttle it was given is wrong: that is what the I part is for
        Params p = fp;  p.hover_throttle = fp.hover_throttle * 0.75;     // 25 percent too low
        HalSim hal(qp, rs);  start_on_the_ground(hal, qp);
        Flight f(p);
        f.takeoff_to(5.0);
        Flew r = run(f, hal, 18.0, 5.0);
        std::printf("        (hover throttle 25%% too low: settled %.3f m, worst %.3f m off)\n", r.final_m, r.worst_hold);
        CHECK(std::fabs(r.final_m - 5.0) < 0.35, "a badly wrong hover throttle is learned away and it still holds 5 m");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
