// Mission actions, home and rally points, keep-in and no-go shapes: flown in the simulator, sent over the MAVLink link.
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "check.h"
#include "cfg.h"
#include "flight.h"
#include "hal_sim.h"
#include "mav_gcs.h"
#include "mav_vehicle.h"
#include "plan.h"
#include "run_setup.h"
#include "sim_extras.h"

struct Rig {
    QuadParams qp;  RunSetup rs;  geo::Origin home;
    HalSim hal;  Flight flight;  MemWire wire;  MavVehicle veh;  GcsLink gcs;
    static Params params(const QuadParams& qp, const Cfg& cfg, const RunSetup& rs) {
        Params p;  p.mag_mount = rs.mag_mount;  p.hover_throttle = hover_throttle(cfg, 2.0);  p.mixer = make_mixer(qp.x, qp.y, qp.spin);
        p.est.tilt_gain = 0;  p.est.bias_gain = 0;  p.start_armed = false;  return p;
    }
    double fastest = 0, furthest_n = -1e9;
    Rig(const Cfg& cfg, const Cfg& sim_cfg)
        : qp(QuadParams::from_cfg(cfg)), rs(RunSetup::from_cfgs(cfg, sim_cfg)), hal(qp, rs), flight(params(qp, cfg, rs)), veh(wire.a, 1, ""), gcs(wire.b) {
        home.lat_deg = sim_cfg.num("gps.origin_lat_deg");  home.lon_deg = sim_cfg.num("gps.origin_lon_deg");  home.alt_m = sim_cfg.num("gps.origin_alt_m");
        hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
        hal.sim().set_motor_speed_to(0);
        hal.enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);
    }
    double yaw_cmd = 0;
    void run(double seconds) {
        for (int k = 0; k < (int)(seconds * 400); ++k) {
            flight.set_attitude_target(0, 0, 0, yaw_cmd);  hal.tick();  flight.step(hal);
            veh.service(flight, hal, extras_from_sim(hal, home, qp));  gcs.poll(hal.now_us());
            fastest = std::max(fastest, std::hypot(hal.sim().s.vel.x, hal.sim().s.vel.y));
            furthest_n = std::max(furthest_n, hal.sim().s.pos.x);
        }
    }
    void to_air() { run(8.0);  gcs.arm();  run(0.5);  gcs.takeoff(6);  run(14.0); }
    double north() { return hal.sim().s.pos.x; }
    double east()  { return hal.sim().s.pos.y; }
    double yaw_deg() { return to_euler(hal.sim().s.q).yaw * 57.29578; }
    void deg(double n, double e, double& lat, double& lon) {          // metres on the drone's map -> degrees
        double alt;  geo::from_local(Vec3{n, e, 0}, flight.nav().origin(), lat, lon, alt);
    }
    int upload(const plan::Plan& p) {                                  // the same way the PLAN page does it
        std::vector<Waypoint> w = plan::expand(p);
        for (Waypoint& q : w) if (q.cmd == DoCmd::None) { const double n = q.lat_deg, e = q.lon_deg;  deg(n, e, q.lat_deg, q.lon_deg); }
        gcs.upload_mission(w);  run(2.0);  return gcs.mission().last_result;
    }
    void add_shape(GeoFence& f, bool keep_out, const std::vector<std::pair<double, double>>& c) {
        f.zone[f.nzones++] = FenceZone{keep_out, f.npts, (int)c.size()};
        for (auto& q : c) { deg(q.first, q.second, f.lat[f.npts], f.lon[f.npts]);  ++f.npts; }
    }
    bool said(const std::string& t) { for (auto& l : gcs.log()) if (l.find(t) != std::string::npos) return true;  return false; }
};

int main() {
    const Cfg cfg(CFG_PATH), sim_cfg(SIM_CFG_PATH);

    {   // the plan <-> the drone's list
        plan::Plan p;  plan::Point a;  a.n = 10;  a.speed = 2;  a.yaw = 90;  plan::Point b;  b.n = 20;  b.release = true;
        p.pts = {a, b};  p.repeat = 2;  p.land_at_end = true;
        const std::vector<Waypoint> w = plan::expand(p);
        CHECK((int)w.size() == 7 && p.items() == 7, "two points with actions, a repeat and a landing are 7 items");
        plan::Plan q;  plan::collapse(w, q);
        CHECK(q.pts.size() == 2 && q.pts[0].speed == 2 && q.pts[0].yaw == 90 && q.pts[1].release && q.repeat == 2 && q.land_at_end, "and come back as the same plan");
        geo::Origin o{47.0, 8.0, 100};
        const plan::ImportResult r = plan::import_wpl(plan::export_wpl(p, o), o, true);
        CHECK(r.ok && r.notes.empty() && r.plan.pts.size() == 2 && r.plan.pts[0].speed == 2 && r.plan.pts[0].yaw == 90 && r.plan.pts[1].release && r.plan.repeat == 2 && r.plan.land_at_end,
              "a saved file keeps the actions and the repeat");
        plan::Plan z;  plan::Point far;  far.n = 20;  z.pts = {far};
        z.fence.nogo.push_back({{8, 8, 12, 12}, {-3, 3, 3, -3}});
        CHECK(plan::has_bad(plan::check(z)), "the checks refuse a leg through a no-go area");
        z.fence.nogo.clear();  CHECK(!plan::has_bad(plan::check(z)), "and accept it without the area");
    }
    {   // the shapes themselves
        LocalFence f;  const double n[4] = {10, 10, 20, 20}, e[4] = {-5, 5, 5, -5};
        for (int i = 0; i < 4; ++i) { f.n[i] = n[i];  f.e[i] = e[i]; }
        f.zone[0] = {true, 0, 4};  f.nzones = 1;
        CHECK(f.allowed(0, 0) && !f.allowed(15, 0), "no-go: outside is allowed, inside is not");
        CHECK(!f.path_ok(0, 0, 30, 0) && f.path_ok(0, 10, 30, 10), "a line through it is refused, a line beside it is fine");
        CHECK(f.path_ok(15, 0, 0, 0), "from inside, the way out is allowed");
    }
    {   // speed, heading, load release, repeat
        Rig r(cfg, sim_cfg);  r.to_air();
        plan::Plan p;  plan::Point a;  a.n = 20;  a.h = 6;  a.speed = 2;  a.yaw = 90;  plan::Point b;  b.n = 20;  b.e = 20;  b.h = 6;  b.release = true;
        p.pts = {a, b};  p.repeat = 1;
        CHECK(r.upload(p) == 0 && r.flight.mission().size() == (int)plan::expand(p).size(), "a mission with actions is accepted");
        r.gcs.download_mission();  r.run(2.0);
        plan::Plan back;  plan::collapse(r.gcs.mission().items, back);
        CHECK(back.pts.size() == 2 && back.pts[0].speed == 2 && back.pts[0].yaw == 90 && back.pts[1].release && back.repeat == 1, "and reads back the same");
        r.fastest = 0;  r.gcs.start_mission();  r.run(8.0);
        CHECK(r.fastest > 1.5 && r.fastest < 2.6, "speed 2 m/s is kept on the first leg");
        r.run(100.0);
        CHECK(r.flight.mission_completed(), "the mission finishes");
        CHECK(r.flight.release_serial() == 2, "the load release is commanded once per round: 2");
        CHECK(std::fabs(std::remainder(r.yaw_deg() - 90, 360)) < 8, "the nose stays at 90 degrees");
        CHECK(std::hypot(r.north() - 20, r.east() - 20) < 2.5 && r.said("Load released"), "it ends at the last point, and says the load was released");
        r.yaw_cmd = -1.0;  r.run(4.0);
        CHECK(std::fabs(std::remainder(r.yaw_deg() + 57.3, 360)) < 8, "when the pilot turns, the mission's heading is dropped");
    }
    {   // a no-go area: refused to fly into, and stopped at the edge
        Rig r(cfg, sim_cfg);  r.to_air();
        GeoFence f;  r.add_shape(f, true, {{15, -15}, {15, 15}, {30, 15}, {30, -15}});
        RallyList rl;  rl.n = 1;  r.deg(-12, 0, rl.lat[0], rl.lon[0]);
        r.gcs.upload_fence(f);  r.gcs.upload_rally(rl);  r.run(3.0);
        CHECK(r.flight.fence().nzones == 1 && r.flight.fence().npts == 4 && r.flight.rally().n == 1, "fence and rally points arrive, one after the other");
        double lat, lon;  r.deg(40, 0, lat, lon);
        r.gcs.go_to(lat, lon);  r.run(1.0);
        CHECK(r.gcs.last_ack().result == 2 && r.said("no-go fence is in the way"), "go-to across the area is refused");
        plan::Plan p;  plan::Point a;  a.n = 40;  a.h = 6;  p.pts = {a};
        r.upload(p);  r.gcs.start_mission();  r.run(1.0);
        CHECK(!r.flight.mission_running() && r.said("outside the fence"), "a mission through it will not start");
        r.gcs.set_param("FENCE_RADIUS", 300);  r.run(0.5);
        r.deg(14, 40, lat, lon);  r.gcs.go_to(lat, lon);  r.run(30.0);      // beside the area: fine
        CHECK(std::hypot(r.north() - 14, r.east() - 40) < 2, "(a spot beside the area is flown to)");
        r.deg(22, 40, lat, lon);  r.gcs.go_to(lat, lon);  r.run(20.0);
        const long before = r.flight.failsafe_serial();
        r.flight.go_to(22, 40);
        double nearest = 1e9;
        for (int k = 0; k < 4000; ++k) {                       // the pilot flies west by hand, straight at the area
            if (k == 0) r.flight.free_position();
            r.flight.set_attitude_target(0, r.flight.pos_mode() == Flight::PosMode::Off ? -0.12 : 0.0, 0, 0);
            r.hal.tick();  r.flight.step(r.hal);  r.veh.service(r.flight, r.hal, extras_from_sim(r.hal, r.home, r.qp));  r.gcs.poll(r.hal.now_us());
            nearest = std::min(nearest, r.east());
        }
        std::printf("        (closest to the edge at east 15: east %.1f, ended at %.1f)\n", nearest, r.east());
        CHECK(r.flight.failsafe_serial() > before && r.said("no-go fence, stopping"), "flying at it by hand: the fence acts");
        CHECK(nearest > 15.0, "and the drone stops before the edge");
        r.gcs.return_home();  r.run(40.0);
        CHECK(!r.flight.armed(), "return home lands");
    }
    {   // rally point and set home
        Rig r(cfg, sim_cfg);  r.to_air();
        double lat, lon;  r.deg(25, 0, lat, lon);
        RallyList rl;  rl.n = 1;  r.deg(30, 0, rl.lat[0], rl.lon[0]);
        r.gcs.upload_rally(rl);  r.run(2.0);
        r.gcs.go_to(lat, lon);  r.run(20.0);  r.gcs.return_home();  r.run(30.0);
        CHECK(!r.flight.armed() && std::hypot(r.north() - 30, r.east()) < 2.5, "return home goes to the nearer rally point and lands there");
        Rig h(cfg, sim_cfg);  h.to_air();
        h.deg(0, 12, lat, lon);  h.gcs.set_home(lat, lon);  h.run(1.0);
        CHECK(std::fabs(h.flight.home_east() - 12) < 0.2 && h.said("Home moved"), "set home moves home");
        h.gcs.return_home();  h.run(30.0);
        CHECK(!h.flight.armed() && std::hypot(h.north(), h.east() - 12) < 2.5, "and return home goes there");
        h.gcs.release_load();  h.run(0.5);
        CHECK(h.flight.release_serial() == 1, "the release button reaches the drone");
    }
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
