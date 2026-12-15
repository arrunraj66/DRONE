// test_failsafe: a nearly empty battery lands the drone, a silent ground station sends it home, and the fence stops it (piece 43).
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include "check.h"
#include "cfg.h"
#include "flight.h"
#include "hal_sim.h"
#include "run_setup.h"

struct Rig {
    Cfg cfg{CFG_PATH}, sim_cfg{SIM_CFG_PATH};
    QuadParams qp;  RunSetup rs;  GpsParams gp;  double gps_hz;
    HalSim hal;  Flight f;
    static Params fparams(const QuadParams& q, const Cfg& c, const RunSetup& rs, const std::function<void(Params&)>& tweak) {
        Params p;  p.hover_throttle = hover_throttle(c, 2.0);  p.mixer = make_mixer(q.x, q.y, q.spin);
        p.mag_mount = rs.mag_mount;  p.est.tilt_gain = 0;  p.est.bias_gain = 0;  p.start_armed = false;
        if (tweak) tweak(p);
        return p;
    }
    explicit Rig(std::function<void(Params&)> tweak = nullptr)
        : qp(QuadParams::from_cfg(cfg)), rs(RunSetup::from_cfgs(cfg, sim_cfg)), gp(GpsParams::from_cfg(sim_cfg)), gps_hz(gps_rate_from_cfg(cfg)),
          hal(qp, rs), f(fparams(qp, cfg, rs, tweak)) {
        hal.enable_gps(gp, gps_hz, rs.seed);
        hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
        hal.sim().set_motor_speed_to(0);
    }
    void run(double seconds) {
        for (int k = 0, n = (int)(seconds * 400); k < n; ++k) { f.set_attitude_target(0, 0, 0, 0);  hal.tick();  f.step(hal); }
    }
    void fly(double height = 5.0) {                         // settle, arm, take off, hold the spot
        run(15.0);  f.arm();  f.takeoff_to(height);  run(14.0);
    }
    double up()   { return -hal.sim().s.pos.z; }
    double away() { return std::hypot(hal.sim().s.pos.x, hal.sim().s.pos.y); }
};

int main() {
    std::puts("failsafes: battery, link, fence");

    { // 1) battery
        Rig r;  r.fly();
        r.f.report_battery_pct(50);  r.run(2.0);
        CHECK(r.f.failsafe_serial() == 0 && r.f.mode() != Flight::Mode::Landing, "battery 50 %: nothing happens");
        r.f.report_battery_pct(9);  r.run(0.5);
        CHECK(r.f.failsafe_serial() == 1 && r.f.mode() == Flight::Mode::Landing && std::string(r.f.failsafe_text()).find("battery") != std::string::npos, "battery 9 %: it starts landing and says why");
        r.run(30.0);
        CHECK(!r.f.armed() && r.up() < 0.5, "and it comes down and stops the motors");
        Rig u;  u.fly();  u.f.report_battery_pct(-1);  u.run(3.0);
        CHECK(u.f.failsafe_serial() == 0, "battery unknown: no failsafe (nothing to go on)");
        Rig g;  g.run(15.0);  g.f.arm();  g.f.report_battery_pct(5);  g.run(1.0);
        CHECK(g.f.failsafe_serial() == 0, "on the ground with a low battery: nothing to land (the arming check refuses instead)");
        Rig o([](Params& p) { p.batt_crit_pct = 0; });  o.fly();  o.f.report_battery_pct(3);  o.run(3.0);
        CHECK(o.f.failsafe_serial() == 0 && o.f.mode() != Flight::Mode::Landing, "BATT_CRIT_PCT = 0 switches it off");
    }
    { // 2) the ground station goes silent: fly home, land
        Rig r;  r.fly();
        r.f.go_to(30, 0);  r.run(25.0);
        const double out = r.away();
        std::printf("        (flew out %.1f m)\n", out);
        CHECK(out > 25, "(the drone is 30 m from home)");
        r.f.report_link_age_s(0.4);  r.run(2.0);
        CHECK(r.f.failsafe_serial() == 0, "a link that was heard a moment ago: nothing");
        r.f.report_link_age_s(6.0);  r.run(0.5);
        CHECK(r.f.failsafe_serial() == 1 && r.f.returning_home() && std::string(r.f.failsafe_text()).find("home") != std::string::npos, "silent for 6 s: it turns for home and says so");
        r.f.report_link_age_s(0.2);                             // the link comes back: it still finishes the trip
        r.run(45.0);
        std::printf("        (after the trip: %.1f m from home, height %.2f m, armed=%d)\n", r.away(), r.up(), (int)r.f.armed());
        CHECK(!r.f.armed() && r.away() < 4.0 && r.up() < 0.5, "it landed within 4 m of where it took off, motors stopped");
        CHECK(r.f.failsafe_serial() == 1, "and it acted only once");

        Rig n;  n.fly();  n.f.go_to(30, 0);  n.run(20.0);
        n.f.report_link_age_s(-1);  n.run(10.0);
        CHECK(n.f.failsafe_serial() == 0, "a ground station that was never heard: no link failsafe");
        Rig o([](Params& p) { p.link_fs_s = 0; });  o.fly();  o.f.report_link_age_s(100);  o.run(5.0);
        CHECK(o.f.failsafe_serial() == 0, "LINK_FS_S = 0 switches it off");
        Rig w;  w.run(15.0);  w.f.arm();  w.f.report_link_age_s(100);  w.run(3.0);
        CHECK(w.f.failsafe_serial() == 0, "on the ground: nothing to do");
        Rig c;  c.fly();  c.f.go_to(30, 0);  c.run(20.0);
        c.f.report_link_age_s(8.0);  c.run(0.5);
        c.f.hold_position();  c.run(1.0);
        CHECK(!c.f.returning_home() && c.f.pos_mode() == Flight::PosMode::Hold, "a command during the trip home ends it");
    }
    { // 3) the fence
        Rig r;  r.fly();
        r.f.go_to(150, 0);  r.run(40.0);
        std::printf("        (sent to 150 m; it is %.1f m out, fence 100 m, text: %s)\n", r.away(), r.f.failsafe_text());
        CHECK(r.f.failsafe_serial() == 1 && std::string(r.f.failsafe_text()).find("fence") != std::string::npos, "sent past the 100 m fence: the fence fires, once");
        CHECK(r.away() > 99 && r.away() < 112 && r.f.pos_mode() == Flight::PosMode::Hold && r.f.armed(), "it holds position just outside the line, still flying");
        r.f.go_to(40, 0);  r.run(30.0);
        CHECK(r.away() < 60 && r.f.failsafe_serial() == 1, "told to come back, it does, with no further fuss");
        r.f.go_to(150, 0);  r.run(40.0);
        CHECK(r.f.failsafe_serial() == 2, "going out again fires the fence again");

        Rig off([](Params& p) { p.fence_radius = 0; });  off.fly();
        off.f.go_to(150, 0);  off.run(40.0);
        CHECK(off.f.failsafe_serial() == 0 && off.away() > 130, "FENCE_RADIUS = 0: no limit");

        Rig hi([](Params& p) { p.fence_alt = 20; });  hi.run(15.0);  hi.f.arm();  hi.f.takeoff_to(40);  hi.run(50.0);
        std::printf("        (asked for 40 m, height limit 20 m: height %.1f m)\n", hi.up());
        CHECK(hi.f.failsafe_serial() == 1 && hi.up() > 15 && hi.up() < 21.5, "a height limit of 20 m: the climb stops just under it");
    }
    { // 4) missions and the fence
        Rig r;  r.fly();
        Waypoint a;  a.lat_deg = r.f.nav().origin().lat_deg + 150.0 / 111320.0;  a.lon_deg = r.f.nav().origin().lon_deg;  a.height_m = 5;
        Waypoint b = a;  b.lat_deg = r.f.nav().origin().lat_deg + 50.0 / 111320.0;
        Waypoint c = b;  c.height_m = 80;
        r.f.set_mission({a});
        CHECK(r.f.start_mission() == Flight::MissionStart::OutsideFence, "a mission with a point 150 m out is refused");
        r.f.set_mission({c});
        CHECK(r.f.start_mission() == Flight::MissionStart::OutsideFence, "so is one with a point 80 m up");
        r.f.set_mission({b});
        CHECK(r.f.start_mission() == Flight::MissionStart::Ok, "and one inside the fence starts");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
