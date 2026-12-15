// test_mission: the drone flies a list of waypoints by itself (piece 41). Noisy IMU, noisy GPS, like test_poshold.
#include <cmath>
#include <cstdio>
#include <vector>
#include "check.h"
#include "cfg.h"
#include "flight.h"
#include "geo.h"
#include "hal_sim.h"
#include "run_setup.h"

struct Rig {
    Cfg cfg{CFG_PATH}, sim_cfg{SIM_CFG_PATH};
    QuadParams qp;  RunSetup rs;  GpsParams gp;  double gps_hz;
    HalSim hal;  Flight f;
    static QuadParams quad(const Cfg& c, double drag) { QuadParams q = QuadParams::from_cfg(c);  if (drag > 0) q.drag_body_cda = drag;  return q; }
    static Params fparams(const QuadParams& q, const Cfg& c, const RunSetup& rs) {
        Params p;  p.hover_throttle = hover_throttle(c, 2.0);  p.mixer = make_mixer(q.x, q.y, q.spin);
        p.mag_mount = rs.mag_mount;  p.est.tilt_gain = 0;  p.est.bias_gain = 0;  p.start_armed = false;  return p;
    }
    explicit Rig(double drag = 0, bool with_gps = true)
        : qp(quad(cfg, drag)), rs(RunSetup::from_cfgs(cfg, sim_cfg)), gp(GpsParams::from_cfg(sim_cfg)), gps_hz(gps_rate_from_cfg(cfg)),
          hal(qp, rs), f(fparams(qp, cfg, rs)) {
        if (with_gps) hal.enable_gps(gp, gps_hz, rs.seed);
        hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
        hal.sim().set_motor_speed_to(0);
    }
    double max_tilt = 0;
    // run; returns early when `stop` says so. Level + yaw 0 is always asked (position modes override roll and pitch)
    template <class Stop> double run_until(double seconds, Stop stop) {
        const int n = (int)(seconds * 400);  int k = 0;
        for (; k < n; ++k) {
            f.set_attitude_target(0, 0, 0, 0);  hal.tick();  f.step(hal);
            const Euler e = to_euler(hal.sim().s.q);
            max_tilt = std::fmax(max_tilt, std::fmax(std::fabs(e.roll), std::fabs(e.pitch)));
            if (stop()) { ++k;  break; }
        }
        return k / 400.0;
    }
    double run(double seconds) { return run_until(seconds, [] { return false; }); }
    void to_air(double height) { f.arm();  run(8.0);  f.takeoff_to(height);  run(14.0); }
    // a place given in metres north / east of the first fix, as a waypoint
    Waypoint wp(double n, double e, double h, double hold = 0, bool land = false) {
        Waypoint w;  double alt;
        geo::from_local(Vec3{n, e, 0}, f.nav().origin(), w.lat_deg, w.lon_deg, alt);
        w.height_m = (float)h;  w.hold_s = (float)hold;  w.land = land;  return w;
    }
    double north() { return hal.sim().s.pos.x; }
    double east()  { return hal.sim().s.pos.y; }
    double up()    { return -hal.sim().s.pos.z; }
    double from(double n, double e) { return std::hypot(north() - n, east() - e); }
};

int main() {
    std::puts("mission checks (noisy IMU, noisy GPS)");

    { // 1) a square, 20 m sides, then it stays at the last corner
        Rig r;  r.to_air(5.0);
        CHECK(r.f.set_mission({r.wp(20, 0, 6), r.wp(20, 20, 6), r.wp(0, 20, 6), r.wp(0, 0, 6)}), "four waypoints are accepted");
        CHECK(r.f.start_mission() == Flight::MissionStart::Ok, "mission starts");
        CHECK(r.f.mission_running(), "and says it is running");
        std::vector<double> t_reach;  long seen = r.f.mission_reached_serial();  double t = 0;
        std::vector<int> order;
        while (t < 90 && r.f.mission_running()) {
            t += r.run(0.1);
            if (r.f.mission_reached_serial() != seen) { seen = r.f.mission_reached_serial();  t_reach.push_back(t);  order.push_back(r.f.mission_reached_seq()); }
        }
        std::printf("        (square: %zu items reached, done after %.1f s, worst lean %.2f rad)\n", order.size(), t, r.max_tilt);
        CHECK(order.size() == 4 && order[0] == 0 && order[1] == 1 && order[2] == 2 && order[3] == 3, "all four reached, in order");
        CHECK(!r.f.mission_running() && t < 80, "and the mission ends by itself within 80 s");
        r.run(10.0);
        std::printf("        (ended %.2f m from the last corner, height %.2f m)\n", r.from(0, 0), r.up());
        CHECK(r.from(0, 0) < 1.5, "it stays at the last corner");
        CHECK(std::fabs(r.up() - 6.0) < 1.2, "at the height of the last item (6 m, the barometer wanders a little)");
        CHECK(r.f.pos_mode() == Flight::PosMode::Hold && r.f.armed(), "holding position, motors on");
        CHECK(r.max_tilt < 0.45, "never leaning past its limit on the way");
    }
    { // 2) wait at a waypoint: 4 s
        Rig r;  r.to_air(5.0);
        r.f.set_mission({r.wp(15, 0, 5, 4.0), r.wp(15, 15, 5)});
        r.f.start_mission();
        long seen = r.f.mission_reached_serial();  double t = 0, t0 = -1, t1 = -1;
        while (t < 60 && r.f.mission_running()) {
            t += r.run(0.05);
            if (r.f.mission_reached_serial() != seen) { seen = r.f.mission_reached_serial();  (t0 < 0 ? t0 : t1) = t; }
        }
        std::printf("        (first item reached at %.1f s, second at %.1f s)\n", t0, t1);
        CHECK(t0 > 0 && t1 > 0, "both items reached");
        CHECK(t0 > 6.5, "the first item is reported only after the 4 s wait (15 m takes at least 3 s to fly)");
        CHECK(t1 - t0 > 2.5 && t1 - t0 < 8.0, "and the second comes after the flight on, without another wait");
    }
    { // 3) height changes along the way: 4 m, then 10 m, then 4 m
        Rig r;  r.to_air(5.0);
        r.f.set_mission({r.wp(10, 0, 4), r.wp(20, 0, 10), r.wp(30, 0, 4)});
        r.f.start_mission();
        double hmax = 0, hmin = 99;
        while (r.f.mission_running()) {
            r.run(0.1);  hmax = std::fmax(hmax, r.up());  if (r.f.mission_index() == 0) hmin = std::fmin(hmin, r.up());
            if (r.hal.now_us() > 400e6) break;
        }
        r.run(8.0);
        std::printf("        (highest %.1f m; ended at %.1f m, %.2f m from the last point)\n", hmax, r.up(), r.from(30, 0));
        CHECK(hmax > 8.5, "it climbed towards the 10 m item");
        CHECK(std::fabs(r.up() - 4.0) < 1.2 && r.from(30, 0) < 1.5, "and came back to 4 m over the last point");
    }
    { // 4) the last item is a landing point at 10 N 10 E
        Rig r;  r.to_air(5.0);
        r.f.set_mission({r.wp(10, 0, 5), r.wp(10, 10, 5, 0, true)});
        r.f.start_mission();
        r.run_until(90, [&] { return !r.f.armed(); });
        std::printf("        (landed at north %.2f east %.2f, armed=%d)\n", r.north(), r.east(), (int)r.f.armed());
        CHECK(!r.f.armed() && r.up() < 0.5, "it lands and the motors stop");
        CHECK(r.from(10, 10) < 2.0, "within 2 m of the landing point");
        CHECK(!r.f.mission_running(), "and the mission is over");
    }
    { // 5) "land here" (latitude 0, longitude 0 on the landing item)
        Rig r;  r.to_air(5.0);
        Waypoint L;  L.land = true;
        r.f.set_mission({r.wp(8, 0, 5), L});
        r.f.start_mission();
        r.run_until(90, [&] { return !r.f.armed(); });
        std::printf("        (landed at north %.2f east %.2f)\n", r.north(), r.east());
        CHECK(!r.f.armed() && r.from(8, 0) < 3.0, "a landing item with no place lands where the drone is when it gets to it");
    }
    { // 6) any other command ends the mission
        Rig r;  r.to_air(5.0);
        r.f.set_mission({r.wp(30, 0, 5), r.wp(30, 30, 5)});
        r.f.start_mission();
        r.run(4.0);
        CHECK(r.f.mission_running(), "(running)");
        r.f.hold_position();
        CHECK(!r.f.mission_running(), "hold position ends the mission");
        r.run(10.0);
        const double n = r.north();
        r.run(5.0);
        std::printf("        (stopped at north %.1f; still %.2f m from there 5 s later)\n", n, r.from(n, 0));
        CHECK(r.from(n, 0) < 1.0 && r.north() < 29, "and the drone stays where it stopped");
        r.f.start_mission(1);
        CHECK(r.f.mission_running() && r.f.mission_index() == 1, "a mission can start from item 1");
        r.f.land();
        CHECK(!r.f.mission_running(), "land ends it too");
    }
    { // 7) refusals
        Rig r;
        CHECK(r.f.start_mission() == Flight::MissionStart::NotArmed, "not armed: refused");
        r.f.arm();  r.run(2.0);
        CHECK(r.f.start_mission() == Flight::MissionStart::NoGps, "no GPS fix yet: refused");
        r.run(8.0);
        Waypoint w;  geo::Origin o = r.f.nav().origin();  w.lat_deg = o.lat_deg + 0.001;  w.lon_deg = o.lon_deg;
        r.f.set_mission({w});
        CHECK(r.f.start_mission() == Flight::MissionStart::NotFlying, "on the ground: refused");
        r.f.takeoff_to(5.0);  r.run(1.0);
        CHECK(r.f.start_mission() == Flight::MissionStart::NotFlying, "still climbing: refused");
        r.run(14.0);
        r.f.set_mission({});
        CHECK(r.f.start_mission() == Flight::MissionStart::Empty, "an empty list: refused");
        Waypoint far;  far.lat_deg = o.lat_deg + 0.03;  far.lon_deg = o.lon_deg;
        r.f.set_mission({far});
        CHECK(r.f.start_mission() == Flight::MissionStart::TooFar, "a waypoint over 2 km away: refused");
        r.f.set_mission({r.wp(5, 0, 5)});
        CHECK(r.f.start_mission(3) == Flight::MissionStart::Empty, "starting from an item that does not exist: refused");
        r.f.start_mission();
        CHECK(!r.f.set_mission({r.wp(1, 1, 5)}), "a running mission cannot be replaced");
        r.f.stop_mission();
        std::vector<Waypoint> big(MISSION_MAX + 1, r.wp(1, 1, 5));
        CHECK(!r.f.set_mission(big), "a mission longer than the limit is refused");
    }
    { // 8) wind 6 m/s from the north: the square is still flown
        Rig r(0.05);
        r.hal.sim().wind.speed_mps = 6;  r.hal.sim().wind.from_deg = 0;
        r.to_air(5.0);
        r.f.set_mission({r.wp(20, 0, 5), r.wp(20, 20, 5), r.wp(0, 20, 5), r.wp(0, 0, 5)});
        r.f.start_mission();
        double t = 0;  while (t < 150 && r.f.mission_running()) t += r.run(0.1);
        r.run(8.0);
        std::printf("        (windy square: done after %.1f s, ended %.2f m from the last corner)\n", t, r.from(0, 0));
        CHECK(!r.f.mission_running() && r.from(0, 0) < 2.5, "in a 6 m/s wind it still gets through the whole square");
    }
    { // 9) the GPS drops out for 5 s in the middle of a mission: it waits, then carries on
        Rig r;  r.to_air(5.0);
        r.f.set_mission({r.wp(25, 0, 5), r.wp(25, 25, 5)});
        r.f.start_mission();
        r.run(3.0);
        r.hal.disable_gps();  r.run(5.0);
        CHECK(r.f.mission_running() && r.up() > 3.0 && r.max_tilt < 0.5, "GPS gone: the mission waits, the drone stays up and level");
        r.hal.enable_gps(r.gp, r.gps_hz, r.rs.seed);
        double t = 0;  while (t < 90 && r.f.mission_running()) t += r.run(0.1);
        r.run(8.0);
        std::printf("        (GPS back: mission done, ended %.2f m from the last point)\n", r.from(25, 25));
        CHECK(!r.f.mission_running() && r.from(25, 25) < 2.5, "GPS back: it finishes the mission");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
