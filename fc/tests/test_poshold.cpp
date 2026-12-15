// test_poshold: the drone holds a spot on the map, flies to another, and no longer leans over by itself (piece 40).
// Every flight here uses the NOISY sensors of sim_sensors.cfg (biased gyro, GPS noise and delay), the hard case.
#include <cmath>
#include <cstdio>
#include "check.h"
#include "cfg.h"
#include "flight.h"
#include "hal_sim.h"
#include "run_setup.h"

struct Trace { double max_tilt = 0, max_dist = 0, max_speed = 0, end_dist = 0, end_tilt = 0, overshoot = 0; };

struct Rig {
    Cfg cfg{CFG_PATH}, sim_cfg{SIM_CFG_PATH};
    QuadParams qp;  RunSetup rs;  GpsParams gp;  double gps_hz;
    HalSim hal;  Flight f;
    static RunSetup with_seed(RunSetup r, uint64_t seed) { if (seed) r.seed = seed;  return r; }
    static QuadParams quad(const Cfg& c, double wind_drag) { QuadParams q = QuadParams::from_cfg(c);  if (wind_drag > 0) q.drag_body_cda = wind_drag;  return q; }
    static Params fparams(const QuadParams& q, const Cfg& c, const RunSetup& rs) {
        Params p;  p.hover_throttle = hover_throttle(c, 2.0);  p.mixer = make_mixer(q.x, q.y, q.spin);
        p.mag_mount = rs.mag_mount;  p.est.tilt_gain = 0;  p.est.bias_gain = 0;  p.start_armed = false;  return p;
    }
    explicit Rig(bool with_gps = true, double drag = 0, uint64_t seed = 0)
        : qp(quad(cfg, drag)), rs(with_seed(RunSetup::from_cfgs(cfg, sim_cfg), seed)), gp(GpsParams::from_cfg(sim_cfg)), gps_hz(gps_rate_from_cfg(cfg)),
          hal(qp, rs), f(fparams(qp, cfg, rs)) {
        if (with_gps) hal.enable_gps(gp, gps_hz, rs.seed);
        hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
        hal.sim().set_motor_speed_to(0);
    }
    double yaw_cmd = 0;
    // run `seconds`; the drone is told "level, yaw as set" every tick (a position mode overrides roll and pitch)
    Trace run(double seconds, double cn = 0, double ce = 0) {
        Trace t;  const int n = (int)(seconds * 400);
        for (int k = 0; k < n; ++k) {
            f.set_attitude_target(0, 0, 0, yaw_cmd);
            hal.tick();  f.step(hal);
            const Euler e = to_euler(hal.sim().s.q);
            t.max_tilt = std::fmax(t.max_tilt, std::fmax(std::fabs(e.roll), std::fabs(e.pitch)));
            const Vec3 p = hal.sim().s.pos, v = hal.sim().s.vel;
            t.max_dist = std::fmax(t.max_dist, std::hypot(p.x - cn, p.y - ce));
            t.max_speed = std::fmax(t.max_speed, std::hypot(v.x, v.y));
            t.end_dist = std::hypot(p.x - cn, p.y - ce);  t.end_tilt = std::fmax(std::fabs(e.roll), std::fabs(e.pitch));
        }
        return t;
    }
    Vec3 pos() { return hal.sim().s.pos; }
    void to_air(double height) { f.arm();  run(8.0);  f.takeoff_to(height);  run(12.0); }
};

int main() {
    std::puts("position hold checks (noisy IMU, noisy GPS)");

    { // 1) the flaw this piece fixes: without GPS the same noisy flight leans over and leaves
        Rig r(false);
        r.f.arm();  r.run(8.0);  r.f.takeoff_to(5.0);
        const Trace t = r.run(40.0);
        std::printf("        (no GPS, 40 s after take off: strayed %.0f m, worst lean %.2f rad)\n", t.max_dist, t.max_tilt);
        CHECK(t.max_dist > 30 || t.max_tilt > 0.5, "WITHOUT a GPS the noisy drone leans over and leaves (the flaw found in piece 39)");
        CHECK(!r.f.hold_position(), "and without a GPS it refuses to hold a position, rather than pretending");
    }
    { // 2) with the GPS: hover for two minutes
        Rig r;
        r.f.arm();  r.run(8.0);
        CHECK(!r.f.hold_position() || r.f.gps_ok(), "(a position is only held once the GPS knows where it is)");
        r.f.takeoff_to(5.0);
        r.run(14.0);
        CHECK(r.f.pos_mode() == Flight::PosMode::Hold, "after take off it holds its spot by itself");
        const Trace t = r.run(120.0);
        std::printf("        (120 s hover: worst lean %.3f rad, strayed at most %.2f m, ended %.2f m off, height %.2f m)\n", t.max_tilt, t.max_dist, t.end_dist, -r.pos().z);
        CHECK(t.max_tilt < 0.12, "it no longer leans over: worst lean under 0.12 rad (7 degrees) in two minutes");
        CHECK(t.max_dist < 2.0, "it stays within 2 m of where it took off");
        CHECK(r.f.gps_ok() && r.f.pos_active(), "and says it is flying by GPS");
        CHECK(std::fabs(r.f.nav().north_m() - r.pos().x) < 1.2 && std::fabs(r.f.nav().east_m() - r.pos().y) < 1.2, "its idea of where it is stays within 1.2 m of the truth");
    }
    { // 3) take off BEFORE the GPS has a fix: it waits, then holds
        Rig r;
        r.f.arm();  r.f.takeoff_to(5.0);                          // the simulated receiver needs 5 s for a fix
        r.run(3.0);
        CHECK(r.f.pos_mode() == Flight::PosMode::Off && !r.f.gps_ok(), "no fix yet: no position mode");
        const Trace t = r.run(15.0);
        CHECK(r.f.pos_mode() == Flight::PosMode::Hold, "once the fix arrives it starts holding by itself");
        std::printf("        (fix at 5 s: after 18 s it is %.1f m from its start)\n", t.end_dist);
    }
    { // 4) fly to a spot 30 m north
        Rig r;  r.to_air(5.0);
        CHECK(r.f.go_to(30, 0), "go to 30 m north: accepted");
        CHECK(r.f.pos_mode() == Flight::PosMode::GoTo, "mode: going");
        const Trace t = r.run(25.0, 30, 0);
        const Vec3 p = r.pos();
        std::printf("        (30 m north: ended at north %.2f east %.2f, top speed %.2f m/s, worst lean %.2f rad)\n", p.x, p.y, t.max_speed, t.max_tilt);
        CHECK(std::hypot(p.x - 30, p.y) < 1.5, "it arrives within 1.5 m");
        CHECK(p.x < 33.0, "without overshooting by more than 3 m");
        CHECK(t.max_speed < 5.6 && t.max_speed > 3.0, "at a sensible ground speed (the limit is 5 m/s)");
        CHECK(t.max_tilt < 0.45, "never leaning further than its limit allows (0.35 rad plus the normal wobble)");
        CHECK(r.f.pos_mode() == Flight::PosMode::Hold, "having arrived, it switches to holding there");
        const Trace h = r.run(20.0, 30, 0);
        CHECK(h.max_dist < 2.0, "and stays there");
    }
    { // 5) the nose points east, and it is still sent north-east correctly: north and east are WORLD directions
        Rig r;  r.yaw_cmd = 1.5707963;  r.to_air(5.0);
        r.f.go_to(20, 20);
        r.run(30.0, 20, 20);
        const Vec3 p = r.pos();
        std::printf("        (nose east, sent to 20 N 20 E: ended at north %.2f east %.2f)\n", p.x, p.y);
        CHECK(std::hypot(p.x - 20, p.y - 20) < 2.0, "turned 90 degrees, it still reaches the right spot on the map");
    }
    { // 6) wind: 6 m/s from the north pushes it south; it leans into the wind and holds
        Rig r(true, 0.05);
        r.hal.sim().wind.speed_mps = 6;  r.hal.sim().wind.from_deg = 0;
        r.to_air(5.0);
        const Trace t = r.run(40.0);
        std::printf("        (6 m/s wind: ended %.2f m off, worst %.2f m, worst lean %.3f rad)\n", t.end_dist, t.max_dist, t.max_tilt);
        CHECK(t.end_dist < 2.0, "in a 6 m/s wind it holds its spot within 2 m after the first minute");
        CHECK(t.max_tilt < 0.4, "by leaning into the wind");
    }
    { // 7) the GPS dies and comes back
        Rig r;  r.to_air(5.0);
        r.run(5.0);
        r.hal.disable_gps();
        r.run(3.0);
        CHECK(!r.f.gps_ok() && !r.f.pos_active(), "with no GPS fixes for 3 s it knows the GPS is lost");
        CHECK(r.f.pos_mode() == Flight::PosMode::Hold, "but remembers it was asked to hold");
        const Trace t = r.run(6.0);
        std::printf("        (GPS gone for 9 s: strayed %.1f m, lean %.2f rad)\n", r.pos().x, t.max_tilt);
        CHECK(t.max_tilt < 0.4 && -r.pos().z > 3.0, "meanwhile it stays level and in the air, not out of control");
        r.hal.enable_gps(r.gp, r.gps_hz, r.rs.seed);
        const Trace b = r.run(25.0);
        std::printf("        (GPS back: %.1f m from where it started, ended %.2f m off)\n", b.max_dist, b.end_dist);
        CHECK(r.f.gps_ok() && r.f.pos_active(), "when the GPS comes back it flies by it again");
        CHECK(b.end_tilt < 0.15, "and settles level");
    }
    { // 8) land from a hold: it comes straight down over its spot
        Rig r;  r.to_air(5.0);
        r.f.go_to(10, 5);  r.run(20.0, 10, 5);
        r.f.land();
        r.run(25.0, 10, 5);
        const Vec3 p = r.pos();
        std::printf("        (landed at north %.2f east %.2f)\n", p.x, p.y);
        CHECK(!r.f.armed() && r.f.pos_mode() == Flight::PosMode::Off, "it lands, disarms and leaves the position mode");
        CHECK(std::hypot(p.x - 10, p.y - 5) < 2.0, "within 2 m of the spot it was hovering over");
    }
    { // 9) not just one lucky seed: eight different sensor "personalities", three minutes of hover each
        double worst_tilt = 0, worst_stray = 0, worst_yaw = 0;  int ok = 0;
        for (uint64_t seed = 2; seed <= 9; ++seed) {
            Rig q(true, 0, seed);
            q.to_air(5.0);
            const Trace t = q.run(180.0);
            const double yaw_err = std::fabs(std::remainder(to_euler(q.f.estimator().attitude()).yaw - to_euler(q.hal.sim().s.q).yaw, 2 * M_PI));
            worst_tilt = std::fmax(worst_tilt, t.max_tilt);  worst_stray = std::fmax(worst_stray, t.max_dist);  worst_yaw = std::fmax(worst_yaw, yaw_err);
            if (t.max_tilt < 0.12 && t.max_dist < 3.0) ++ok;
        }
        std::printf("        (8 seeds x 3 min: worst lean %.3f rad, worst stray %.2f m, worst heading error %.1f deg)\n", worst_tilt, worst_stray, worst_yaw * 180 / M_PI);
        CHECK(ok == 8, "all eight stay level and within 3 m of their spot for three minutes");
        CHECK(worst_yaw < 0.2, "and the heading the drone believes stays within 11 degrees of the truth (the compass is not calibrated here)");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
