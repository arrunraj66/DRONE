// test_height_est: how high are we and how fast are we going up (piece 38).
#include <cmath>
#include <cstdio>
#include "check.h"
#include "cfg.h"
#include "hal_sim.h"
#include "est.h"
#include "height_est.h"
#include "run_setup.h"

static const double G = 9.80665;

// Fly the simulator for `seconds` at a fixed throttle, running the estimator on what the Hal hands out.
struct Run { double worst_h = 0, worst_v = 0, final_h = 0, final_truth = 0, final_v = 0, final_truth_v = 0, bias = 0; };
static Run fly(const QuadParams& qp, const RunSetup& rs, double u, double seconds, double extra_accel_bias = 0) {
    HalSim hal(qp, rs);
    hal.sim().set_motor_speed_to(u);
    HeightEstimator est;
    AttitudeEstimator att;
    Run r;
    const int ticks = (int)(seconds * 400);
    for (int k = 0; k < ticks; ++k) {
        MotorCommand m;  for (auto& c : m.u) c = u;
        hal.write_motors(m);
        hal.tick();
        ImuSample imu = hal.read_imu();
        if (extra_accel_bias != 0) imu.accel.z += extra_accel_bias;     // pretend the chip reads a bit wrong
        att.update(imu);
        est.predict(imu, att.attitude());
        est.correct(hal.read_baro());
        const double truth_h = -hal.sim().s.pos.z, truth_v = -hal.sim().s.vel.z;
        if (est.ready() && k > ticks / 4) {                              // after it has had a moment to settle
            r.worst_h = std::fmax(r.worst_h, std::fabs(est.height_m() - truth_h));
            r.worst_v = std::fmax(r.worst_v, std::fabs(est.climb_mps() - truth_v));
        }
        r.final_h = est.height_m();  r.final_truth = truth_h;
        r.final_v = est.climb_mps(); r.final_truth_v = truth_v;
        r.bias = est.accel_bias();
    }
    return r;
}

int main() {
    std::puts("height estimator checks");
    Cfg cfg(CFG_PATH);
    QuadParams qp = QuadParams::from_cfg(cfg);
    qp.leg_drop_m = 0;                                  // these checks fly in free space
    const double uh = hover_throttle(cfg);
    const RunSetup rs = RunSetup::from_cfgs(Cfg(CFG_PATH), Cfg(SIM_CFG_PATH));

    { // 1) it says nothing until the barometer has learned its reference pressure
        HalSim hal(qp, rs);
        HeightEstimator est;  AttitudeEstimator att;
        hal.tick();
        est.predict(hal.read_imu(), att.attitude());
        est.correct(hal.read_baro());
        CHECK(!est.ready(), "before the barometer has a reference, the estimate is not ready");
    }
    { // 2) hovering: it should settle on the height it is really at, and on zero climb rate
        Run r = fly(qp, rs, uh, 6.0);
        std::printf("        (6 s hover: estimate %.3f m, really %.3f m; climb %.3f vs %.3f m/s; worst %.3f m, %.3f m/s)\n",
                    r.final_h, r.final_truth, r.final_v, r.final_truth_v, r.worst_h, r.worst_v);
        CHECK(r.worst_h < 0.25, "hovering, the height is right to within 25 cm the whole time");
        CHECK(r.worst_v < 0.5, "and the climb rate stays within half a metre per second of the truth");
    }
    { // 3) climbing: it has to follow a real change, not just sit still convincingly
        Run r = fly(qp, rs, uh * 1.08, 6.0);
        std::printf("        (6 s climbing: estimate %.2f m, really %.2f m; climb %.2f vs %.2f m/s; worst %.2f m)\n",
                    r.final_h, r.final_truth, r.final_v, r.final_truth_v, r.worst_h);
        CHECK(r.final_truth > 3.0, "the drone really did climb (otherwise this test proves nothing)");
        CHECK(r.worst_h < 0.6, "while climbing, the height stays within 60 cm of the truth");
        CHECK(std::fabs(r.final_v - r.final_truth_v) < 0.5, "and it knows the climb rate to within half a metre per second");
    }
    { // 4) an accelerometer that reads wrong: the third number learns the error instead of the height running away
        Run good = fly(qp, rs, uh, 10.0);
        Run bad  = fly(qp, rs, uh, 10.0, 0.5);                   // half a m/s^2 out, which is a LOT
        std::printf("        (accelerometer 0.5 m/s2 out: height error %.3f m, learned bias %.3f m/s2)\n",
                    std::fabs(bad.final_h - bad.final_truth), bad.bias);
        CHECK(std::fabs(bad.bias + 0.5) < 0.2, "it learns that the accelerometer is about 0.5 m/s2 out");
        CHECK(bad.worst_h < good.worst_h + 0.25, "so the height is barely any worse than with a perfect chip");
    }
    { // 5) the point of all this: the estimate must be SMOOTHER than the barometer it is built on
        HalSim hal(qp, rs);
        hal.sim().set_motor_speed_to(uh);
        HeightEstimator est;  AttitudeEstimator att;
        double sum_b = 0, sum_b2 = 0, sum_e = 0, sum_e2 = 0;  int n = 0;
        for (int k = 0; k < 4000; ++k) {
            MotorCommand m;  for (auto& c : m.u) c = uh;
            hal.write_motors(m);  hal.tick();
            const ImuSample imu = hal.read_imu();
            att.update(imu);  est.predict(imu, att.attitude());  est.correct(hal.read_baro());
            if (est.ready() && k > 1000) {
                const double truth = -hal.sim().s.pos.z;
                const double eb = est.baro_height_m() - truth, ee = est.height_m() - truth;
                sum_b += eb;  sum_b2 += eb * eb;  sum_e += ee;  sum_e2 += ee * ee;  ++n;
            }
        }
        const double sb = std::sqrt(sum_b2 / n - (sum_b / n) * (sum_b / n));
        const double se = std::sqrt(sum_e2 / n - (sum_e / n) * (sum_e / n));
        std::printf("        (wobble about the truth: raw barometer %.4f m, estimate %.4f m)\n", sb, se);
        CHECK(se < sb * 0.6, "the estimate wobbles far less than the raw barometer does");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
