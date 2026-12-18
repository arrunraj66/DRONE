// test_pid_step: the step-response numbers (libs/step_metrics.h) and what the gains really do to the real flight code.
// Part 1 feeds the metrics made-up responses whose answers are known by hand. Part 2 flies the hovering drone: ask for 10 degrees of roll, measure.
#include <cmath>
#include <cstdio>
#include <vector>
#include "check.h"
#include "flight.h"
#include "lockstep.h"
#include "run_setup.h"
#include "step_metrics.h"

static const double R2D = 180.0 / 3.14159265358979;

// Hovering at 3 m, level. After 0.5 s ask for `deg` degrees of roll (or pitch) and hold it for `hold` s. Returns the metrics of the measured angle.
static StepMetrics fly_step(const Params& fp, const QuadParams& qp, const RunSetup& rs, double deg, double hold, bool pitch) {
    HalSim hal(qp, rs);
    hal.sim().set_motor_speed_to(fp.hover_throttle);  hal.sim().s.pos = {0, 0, -3.0};
    MotorCommand mc;  for (auto& u : mc.u) u = fp.hover_throttle;  hal.write_motors(mc);
    Flight f(fp);
    std::vector<double> t, y;
    const double pre = 0.5;
    for (int k = 0; k < (int)((pre + hold) * 400); ++k) {
        const double now = k / 400.0, cmd = now >= pre ? deg / R2D : 0;
        const Euler tilt = to_euler(f.estimator().attitude());
        const double thr = fp.hover_throttle / std::sqrt(std::fmax(0.5, std::cos(tilt.roll) * std::cos(tilt.pitch)));      // the viewer's tilt compensation
        f.set_attitude_target(thr, pitch ? 0 : cmd, pitch ? cmd : 0, 0);
        hal.tick();  f.step(hal);
        if (now >= pre) { const Euler e = to_euler(hal.sim().s.q);  t.push_back(now - pre);  y.push_back((pitch ? e.pitch : e.roll) * R2D); }
    }
    return step_metrics(t, y, deg);
}

int main() {
    std::puts("step response numbers");
    { // 1) made-up responses with known answers
        std::vector<double> t, y;
        const double tau = 0.2;
        for (int i = 0; i < 400; ++i) { const double x = i * 0.005;  t.push_back(x);  y.push_back(10 * (1 - std::exp(-x / tau))); }      // a plain curve up to 10
        StepMetrics m = step_metrics(t, y, 10);
        CHECK(m.ok && std::fabs(m.rise_s - tau * std::log(9.0)) < 0.011, "first-order curve: rise time = 2.197 x time constant (0.44 s)");
        CHECK(m.overshoot_pct < 0.01, "a plain curve never passes the target");
        CHECK(std::fabs(m.settle_s - tau * std::log(20.0)) < 0.011, "settles to 5 % after 3 time constants (0.60 s)");
        t.clear();  y.clear();
        const double z = 0.3, wn = 10;                                                                                        // a springy one: damping 0.3
        const double wd = wn * std::sqrt(1 - z * z);
        for (int i = 0; i < 800; ++i) {
            const double x = i * 0.005;
            t.push_back(x);
            y.push_back(10 * (1 - std::exp(-z * wn * x) * (std::cos(wd * x) + z / std::sqrt(1 - z * z) * std::sin(wd * x))));
        }
        m = step_metrics(t, y, 10);
        const double want = 100 * std::exp(-3.14159265358979 * z / std::sqrt(1 - z * z));                                     // 37.2 %
        CHECK(std::fabs(m.overshoot_pct - want) < 0.5, "damping 0.3: overshoot is the textbook 37 %");
        CHECK(m.settle_s > 0.8 && m.settle_s < 1.2, "damping 0.3: it rings for about a second before settling to 5 %");
        for (double& v : y) v = -v;
        m = step_metrics(t, y, -10);
        CHECK(std::fabs(m.overshoot_pct - want) < 0.5, "a step downwards gives the same answer");
        CHECK(!step_metrics({0, 1}, {0, 1}, 1).ok && !step_metrics(t, y, 0).ok, "too little data, or a target of zero: not ok");
        std::vector<double> flat(100, 0.0), tt;
        for (int i = 0; i < 100; ++i) tt.push_back(i * 0.01);
        m = step_metrics(tt, flat, 10);
        CHECK(m.ok && m.rise_s < 0 && m.settle_s < 0 && std::fabs(m.final_err - 10) < 1e-9, "a drone that never moves: no rise, no settle, error = the whole step");
    }
    { // 2) the real flight code
        Cfg cfg(CFG_PATH);
        const QuadParams qp = QuadParams::from_cfg(cfg);
        const RunSetup rs = RunSetup::from_cfgs(cfg, Cfg(SIM_CFG_PATH));
        Params fp;  fp.hover_throttle = hover_throttle(qp, 3.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);  fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;
        const StepMetrics d = fly_step(fp, qp, rs, 10, 1.5, false);
        std::printf("        default roll: rise %.3f s, overshoot %.1f %%, settle %.3f s, final error %.2f deg\n", d.rise_s, d.overshoot_pct, d.settle_s, d.final_err);
        CHECK(d.ok && d.rise_s > 0.2 && d.rise_s < 0.5, "default gains: 10 degrees of roll reached (10 to 90 %) in 0.2 to 0.5 s");
        CHECK(d.overshoot_pct < 5, "default gains: hardly any overshoot");
        CHECK(d.settle_s >= 0 && d.settle_s < 1.0 && std::fabs(d.final_err) < 0.5, "default gains: settled within 1 s, and ends within 0.5 degree");
        const StepMetrics dp = fly_step(fp, qp, rs, 10, 1.5, true);
        CHECK(dp.ok && dp.rise_s > 0.2 && dp.rise_s < 0.5 && dp.overshoot_pct < 15, "pitch behaves like roll (rise 0.2 to 0.5 s, overshoot under 15 %)");

        Params slow = fp;  slow.att.roll_angle_p = 2;
        const StepMetrics s = fly_step(slow, qp, rs, 10, 2.5, false);
        std::printf("        angle P 2:    rise %.3f s, overshoot %.1f %%\n", s.rise_s, s.overshoot_pct);
        CHECK(s.rise_s > 2 * d.rise_s, "angle P 5 -> 2: the same step takes more than twice as long");
        Params fast = fp;  fast.att.roll_angle_p = 12;
        const StepMetrics q = fly_step(fast, qp, rs, 10, 1.5, false);
        std::printf("        angle P 12:   rise %.3f s, overshoot %.1f %%\n", q.rise_s, q.overshoot_pct);
        CHECK(q.rise_s < 0.5 * d.rise_s && q.overshoot_pct > 10, "angle P 5 -> 12: less than half the time, but it overshoots by more than 10 %");
        Params weak = fp;  weak.rate.roll_rate_p *= 0.3;
        const StepMetrics w = fly_step(weak, qp, rs, 10, 1.5, false);
        std::printf("        rate P x0.3:  rise %.3f s, overshoot %.1f %%\n", w.rise_s, w.overshoot_pct);
        CHECK(w.overshoot_pct > 15, "rate P x0.3: a weak rate loop lets the angle loop overshoot by more than 15 %");
        Params dead = fp;  dead.rate.roll_rate_p = 0;  dead.rate.roll_rate_i = 0;
        const StepMetrics z0 = fly_step(dead, qp, rs, 10, 1.5, false);
        CHECK(z0.ok && z0.rise_s < 0 && z0.final_err > 8, "rate P and I both zero: the drone cannot turn at all");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
