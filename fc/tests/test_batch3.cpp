// KML files and log comparison, voice call-outs, sensor calibration in the simulator, and the board flying as the autopilot.
#include "mav_inspect.h"
#include "sensor_view.h"
#include <cmath>
#include <cstdio>
#include <deque>
#include <memory>
#include <string>
#include <vector>
#include "calib.h"
#include "callouts.h"
#include "check.h"
#include "cfg.h"
#include "flight.h"
#include "hal_sim.h"
#include "hitl_app.h"
#include "hitl_host.h"
#include "kml.h"
#include "mav_gcs.h"
#include "mav_split.h"
#include "mav_vehicle.h"
#include "plan.h"
#include "run_setup.h"
#include "sim_extras.h"
#include "tlog.h"

static Params drone_params(const Cfg& cfg, const QuadParams& qp, const RunSetup& rs) {
    Params p;  p.mag_mount = rs.mag_mount;  p.hover_throttle = hover_throttle(cfg, 2.0);  p.mixer = make_mixer(qp.x, qp.y, qp.spin);
    p.est.tilt_gain = 0;  p.est.bias_gain = 0;  p.start_armed = false;  return p;
}
static void put_on_ground(HalSim& hal, const QuadParams& qp) {
    hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
    hal.sim().set_motor_speed_to(0);
}

struct Rig {
    QuadParams qp;  RunSetup rs;  geo::Origin home;
    HalSim hal;  Flight flight;  MemWire wire;  MavVehicle veh;  GcsLink gcs;
    Rig(const Cfg& cfg, const Cfg& sim_cfg)
        : qp(QuadParams::from_cfg(cfg)), rs(RunSetup::from_cfgs(cfg, sim_cfg)), hal(qp, rs), flight(drone_params(cfg, qp, rs)), veh(wire.a, 1, ""), gcs(wire.b) {
        home.lat_deg = sim_cfg.num("gps.origin_lat_deg");  home.lon_deg = sim_cfg.num("gps.origin_lon_deg");  home.alt_m = sim_cfg.num("gps.origin_alt_m");
        put_on_ground(hal, qp);
        hal.enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);
        veh.sim_pose = [](void* who, int what, double r, double p) { static_cast<HalSim*>(who)->bench(what, r * geo::PI / 180, p * geo::PI / 180); };
        veh.sim_pose_who = &hal;
    }
    std::vector<Vec3>* mags = nullptr;  calib::Average* acc = nullptr;  calib::Average* gyr = nullptr;
    void run(double seconds) {
        uint64_t seen = 0;
        for (int k = 0; k < (int)(seconds * 400); ++k) {
            flight.set_attitude_target(0, 0, 0, 0);  hal.tick();  flight.step(hal);
            veh.service(flight, hal, extras_from_sim(hal, home, qp));  gcs.poll(hal.now_us());
            if (k % 40 == 0 && (mags || acc || gyr)) {                 // read the sensor messages the way the Calibrate tab does
                const sensorview::Sensors s = sensorview::read(gcs.msg_stats(), hal.now_us());
                if (s.imu.have && s.imus[0].stamp_us != seen) {
                    seen = s.imus[0].stamp_us;
                    if (acc) acc->add({s.imu.ax, s.imu.ay, s.imu.az});
                    if (gyr) gyr->add(Vec3{s.imu.gx, s.imu.gy, s.imu.gz} * (1.0 / 57.2957795));
                    if (mags) mags->push_back({s.mag.x, s.mag.y, s.mag.z});
                }
            }
        }
    }
    bool said(const std::string& t) { for (auto& l : gcs.log()) if (l.find(t) != std::string::npos) return true;  return false; }
};

// a wire that hands the PC's bytes straight to the board's code and keeps what the board answers
struct LoopBoard : Transport {
    std::unique_ptr<HitlApp> app = std::make_unique<HitlApp>();
    std::deque<uint8_t> back;
    void send(const uint8_t* d, size_t n) override {
        uint8_t out[HitlApp::OUT_MAX];
        for (size_t i = 0; i < n; ++i) { const size_t k = app->feed(d[i], out);  back.insert(back.end(), out, out + k); }
    }
    size_t recv(uint8_t* b, size_t cap) override { size_t k = 0;  while (k < cap && !back.empty()) { b[k++] = back.front();  back.pop_front(); }  return k; }
};

static tlog::Log make_log(double lift_at, double extra) {
    tlog::Log l;  l.ok = true;
    for (int i = 0; i <= 200; ++i) {
        tlog::Sample s;  s.t = i * 0.1;  const double t = s.t - lift_at;
        if (t > 0) { s.armed = 1;  s.height_m = std::min(10.0, t * 2) + extra;  s.lat_deg = 47.0 + i * 1e-6;  s.lon_deg = 8.0;  }
        l.rows.push_back(s);
    }
    return l;
}

int main() {
    const Cfg cfg(CFG_PATH), sim_cfg(SIM_CFG_PATH);

    {   // KML
        tlog::Log l = make_log(2.0, 0);  size_t n = 0;
        const std::string k = kml::track(l, "a <test> & more", &n);
        CHECK(n == 180 && k.find("a &lt;test&gt; &amp; more") != std::string::npos, "the track keeps the rows with a position, and the name is made safe");
        CHECK(k.find("8.0000000,47.0000210,") != std::string::npos && k.find("highest 10.0 m") != std::string::npos, "longitude comes first, and the highest point is marked");
        plan::Plan p;  plan::Point a;  a.n = 10;  a.e = 5;  plan::Point b;  b.n = 20;  p.pts = {a, b};
        p.fence.nogo.push_back({{1, 1, 3}, {1, 3, 2}});
        const std::string m = kml::mission(p, geo::Origin{47, 8, 0}, "plan");
        CHECK(m.find("WP2") != std::string::npos && m.find("no-go 1") != std::string::npos && m.find("<LineString>") != std::string::npos, "a plan becomes points, a route and its fences");
    }
    {   // comparing two logs
        const tlog::Log a = make_log(2.0, 0), b = make_log(5.0, 0), c = make_log(5.0, 1.5);
        CHECK(std::fabs(tlog::takeoff_time(a) - 2.3) < 0.15 && std::fabs(tlog::takeoff_time(b) - 5.3) < 0.15, "the take-off moment is found");
        const double shift = tlog::takeoff_time(a) - tlog::takeoff_time(b);
        CHECK(tlog::difference(a, b, 4, shift).rms < 0.01, "lined up at take-off, two equal flights agree");
        CHECK(tlog::difference(a, b, 4, 0).worst > 3, "(without lining up they do not)");
        CHECK(std::fabs(tlog::difference(a, c, 4, shift).worst - 1.5) < 0.05, "a flight 1.5 m higher is found to be 1.5 m higher");
    }
    {   // call-outs
        callouts::Caller c;  callouts::Options o;  callouts::In in;  in.seen = in.link_ok = true;  in.battery_pct = 80;
        std::vector<callouts::Text> t;
        auto words = [&](double now) { std::string s;  for (auto& p : c.update(now, in, t, o)) s += p.text + "|";  return s; };
        CHECK(words(0).empty(), "nothing is said for how things already are");
        in.armed = true;  in.height_mode = 2;
        CHECK(words(1) == "armed|taking off|", "arming and take-off are said");
        in.height_m = 10.2f;  CHECK(words(2).empty(), "(just over the line: not yet)");
        in.height_m = 11.5f;  CHECK(words(3) == "height 10 metres|", "height in steps of 10 m");
        in.height_m = 9.6f;  const std::string a = words(4);  in.height_m = 10.4f;  CHECK(a.empty() && words(5).empty(), "sitting on a line does not chatter");
        t = {{1, 6, "Mission: reached item 3"}, {2, 2, "Failsafe: GPS lost, landing"}, {3, 6, "Mode: hold height"}};
        CHECK(words(10) == "waypoint 3|Failsafe: GPS lost, landing|", "waypoints and failsafes are said, ordinary chatter is not");
        CHECK(words(11).empty(), "each message once");
        in.battery_pct = 18;  CHECK(words(20) == "battery low, 18 percent|", "battery low");
        in.battery_pct = 8;   CHECK(words(30) == "battery critical, 8 percent|", "battery critical");
        in.link_ok = false;   CHECK(words(40) == "link lost|", "link lost");
        in.link_ok = true;  words(45);
        t = {{4, 6, "Mode: taking off"}};
        CHECK(words(46) == "taking off|", "a take-off too short for the heartbeat is still said, from the drone's message");
        in.height_mode = 2;  CHECK(words(47).find("taking off") == std::string::npos, "and not twice");
        o.state = false;  in.link_ok = true;  CHECK(words(50).empty(), "a switched-off group stays quiet");
    }
    {   // the calibration arithmetic
        const Vec3 off{0.3, -0.2, 0.5}, sc{1.03, 0.97, 1.02};
        Vec3 mean[calib::SIDES];
        for (int i = 0; i < calib::SIDES; ++i) {
            const Quat q = from_euler(calib::side(i).roll_deg * geo::PI / 180, calib::side(i).pitch_deg * geo::PI / 180, 0.4);
            const Vec3 t = rotate_inverse(q, Vec3{0, 0, -calib::G});
            mean[i] = Vec3{t.x * sc.x, t.y * sc.y, t.z * sc.z} + off;
            calib::Average av;  for (int k = 0; k < 8; ++k) av.add(mean[i]);
            CHECK(!calib::side_check(i, av), calib::side(i).name);
        }
        calib::Average wrong;  for (int k = 0; k < 8; ++k) wrong.add({0, 0, -calib::G});
        CHECK(calib::side_check(calib::ON_BACK, wrong) != nullptr, "the wrong side is refused");
        const calib::Accel r = calib::solve_accel(mean);
        CHECK(r.ok && norm(r.offset - off) < 1e-6 && std::fabs(r.scale.x - 1 / 1.03) < 1e-6 && std::fabs(r.scale.y - 1 / 0.97) < 1e-6, "six sides give back the offset and the scale");
        const Vec3 centre{15, -10, 7};  std::vector<Vec3> ball, flat;
        for (int i = 0; i < 200; ++i) {
            const double z = -1 + 2 * (i + 0.5) / 200.0, a = i * 2.39996, h = std::sqrt(1 - z * z);
            ball.push_back(centre + Vec3{h * std::cos(a), h * std::sin(a), z} * 45.0);
            flat.push_back(centre + Vec3{std::cos(a), std::sin(a), 0} * 45.0);
        }
        const calib::Sphere s = calib::fit_sphere(ball);
        CHECK(s.ok && norm(s.centre - centre) < 1e-6 && std::fabs(s.radius - 45) < 1e-6, "the compass offset is the centre of the ball");
        CHECK(!calib::fit_sphere(flat).ok, "turning on the spot only is refused");
    }
    {   // calibrating the simulated drone over the link, with faulty sensors
        Rig r(cfg, sim_cfg);
        const Vec3 acc_off{0.35, -0.25, 0.40}, acc_sc{1.02, 0.98, 1.015}, gyr_off{0.02, -0.015, 0.01}, mag_off{12, -8, 6};
        r.hal.faults = {acc_off, acc_sc, gyr_off, mag_off};
        r.run(6.0);
        calib::Average gyr;  r.gyr = &gyr;  r.run(4.0);  r.gyr = nullptr;
        CHECK(!calib::gyro_check(gyr) && norm(gyr.mean() - gyr_off) < 0.015, "the gyro offset is measured");
        Vec3 mean[calib::SIDES];  bool all = true;
        for (int i = 0; i < calib::SIDES; ++i) {
            r.gcs.sim_pose(1, (float)calib::side(i).roll_deg, (float)calib::side(i).pitch_deg);  r.run(2.5);
            calib::Average a;  r.acc = &a;  r.run(2.5);  r.acc = nullptr;
            if (calib::side_check(i, a)) all = false;
            mean[i] = a.mean();
        }
        CHECK(all && r.hal.on_bench(), "the simulator turns the drone onto each of the six sides");
        const calib::Accel acc = calib::solve_accel(mean);
        CHECK(acc.ok && norm(acc.offset - acc_off) < 0.15 && std::fabs(acc.scale.x - 1 / 1.02) < 0.01 && std::fabs(acc.scale.y - 1 / 0.98) < 0.01, "accelerometer offset and scale are found");
        std::vector<Vec3> mags;  r.gcs.sim_pose(2, 0, 0);  r.mags = &mags;  r.run(45.0);  r.mags = nullptr;
        const calib::Sphere sp = calib::fit_sphere(mags);
        std::printf("        (compass: %zu readings, offset %.2f %.2f %.2f, radius %.1f, error %.2f  %s)\n", mags.size(), sp.centre.x, sp.centre.y, sp.centre.z, sp.radius, sp.error, sp.why);
        CHECK(sp.ok && norm(sp.centre - (mag_off + MagParams::from_cfg(sim_cfg).hard_iron_ut)) < 0.5, "the compass offset is found, including the small one the drone always had");
        r.gcs.sim_pose(0, 0, 0);  r.run(4.0);
        CHECK(!r.hal.on_bench() && std::fabs(to_euler(r.hal.sim().s.q).roll) < 0.01, "let go, it goes back to level");
        const Vec3 g = gyr.mean();
        const std::pair<const char*, Vec3> sets[] = {{"INS_GYR_OFF", g}, {"INS_ACC_OFF", acc.offset}, {"INS_ACC_SCL", acc.scale}, {"MAG_OFS", sp.centre}};
        for (const auto& s : sets) {
            r.gcs.set_param(std::string(s.first) + "_X", (float)s.second.x);  r.gcs.set_param(std::string(s.first) + "_Y", (float)s.second.y);
            r.gcs.set_param(std::string(s.first) + "_Z", (float)s.second.z);  r.run(0.3);
        }
        CHECK(std::fabs(r.flight.params().acc_off.z - acc.offset.z) < 1e-4 && std::fabs(r.flight.params().mag_mount.offset.x - sp.centre.x) < 1e-4, "the numbers arrive in the drone");
        r.run(20.0);
        const Euler e = to_euler(r.flight.attitude()), t = to_euler(r.hal.sim().s.q);
        std::printf("        (after calibration: tilt error %.2f %.2f deg, heading error %.2f deg)\n", (e.roll - t.roll) * 57.3, (e.pitch - t.pitch) * 57.3, std::remainder(e.yaw - t.yaw, 2 * geo::PI) * 57.3);
        CHECK(std::fabs(e.roll - t.roll) < 0.015 && std::fabs(e.pitch - t.pitch) < 0.015, "the drone now knows it is level (under 0.9 degrees)");
        CHECK(std::fabs(std::remainder(e.yaw - t.yaw, 2 * geo::PI)) < 0.07, "and which way is north (under 4 degrees)");
        r.gcs.arm();  r.run(1.0);
        CHECK(r.flight.armed(), "and it arms");
        r.gcs.sim_pose(1, 180, 0);  r.run(1.0);
        CHECK(r.gcs.last_ack().result == 2 && !r.hal.on_bench(), "an armed drone cannot be picked up");
    }
    {   // the BOARD's code is the autopilot: ground station -> PC bridge -> board, sensors from the simulator
        const QuadParams qp = QuadParams::from_cfg(cfg);  const RunSetup rs = RunSetup::from_cfgs(cfg, sim_cfg);
        geo::Origin home;  home.lat_deg = sim_cfg.num("gps.origin_lat_deg");  home.lon_deg = sim_cfg.num("gps.origin_lon_deg");  home.alt_m = sim_cfg.num("gps.origin_alt_m");
        HalSim hal(qp, rs);  put_on_ground(hal, qp);  hal.enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);
        MemWire wire;  GcsLink gcs(wire.b);  HitlHost host;
        auto loop = std::make_unique<LoopBoard>();  HitlApp* board = loop->app.get();
        CHECK(host.connect_on(std::move(loop), drone_params(cfg, qp, rs), true), "the board answers and takes the autopilot role");
        size_t whole = 0, broken = 0;
        auto run = [&](double seconds) {
            for (int k = 0; k < (int)(seconds * 400) && host.connected(); ++k) {
                hal.tick();
                uint8_t in[512];
                for (size_t n; (n = wire.a.recv(in, sizeof in)) > 0;) host.mav_up(in, n);
                const LinkExtras x = extras_from_sim(hal, home, qp);
                host.step_auto(hal, x.volts, x.amps, x.remaining_pct);
                mav_split(host.mav_down, [&](const uint8_t* d, size_t n) { if (mav_frame_length(d, n) == (int)n) ++whole; else ++broken;  wire.a.send(d, n); });
                gcs.poll(hal.now_us());
            }
        };
        auto height = [&] { return -hal.sim().s.pos.z; };
        run(9.0);
        CHECK(gcs.state().seen && gcs.link_ok(hal.now_us()) && whole > 50 && !broken && !gcs.bad_packets(), "the board's messages reach the ground station, whole and undamaged");
        gcs.request_params();  run(3.0);
        CHECK(gcs.params_expected() > 30 && (int)gcs.params().size() == gcs.params_expected(), "every parameter is read from the board");
        gcs.arm();  run(1.0);  gcs.takeoff(6);  run(12.0);
        CHECK(board->armed() && std::fabs(height() - 6) < 0.7, "arm and take off to 6 m, ordered over MAVLink");
        double lat, lon, alt;  geo::from_local(Vec3{0, 15, 0}, home, lat, lon, alt);
        gcs.go_to(lat, lon);  run(15.0);
        CHECK(std::hypot(hal.sim().s.pos.x, hal.sim().s.pos.y - 15) < 2.5, "go-to flies 15 m east");
        std::vector<Waypoint> w(2);
        geo::from_local(Vec3{15, 15, 0}, home, w[0].lat_deg, w[0].lon_deg, alt);  w[0].height_m = 6;
        geo::from_local(Vec3{15, 0, 0}, home, w[1].lat_deg, w[1].lon_deg, alt);   w[1].height_m = 8;
        gcs.upload_mission(w);  run(3.0);
        CHECK(gcs.mission().last_result == 0, "a mission is uploaded to the board");
        gcs.start_mission();  run(35.0);
        CHECK(gcs.mission().state == 5 && std::hypot(hal.sim().s.pos.x - 15, hal.sim().s.pos.y) < 2.5 && std::fabs(height() - 8) < 0.8, "and the board flies it to the end");
        gcs.return_home();  run(20.0);
        CHECK(std::hypot(hal.sim().s.pos.x, hal.sim().s.pos.y) < 2.5, "return home");
        gcs.land();  run(20.0);
        CHECK(height() < 0.3 && !board->armed(), "land, and the board disarms");
        CHECK(host.act.bad == 0, "no damaged frames");
    }

    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
