// test_mavlink: the drone and a ground station talk MAVLink to each other (piece 39).
// Both ends live in this one program, joined by a pretend wire in memory, so every run is the same.
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "cfg.h"
#include "flight.h"
#include "hal_sim.h"
#include "mav_gcs.h"
#include "mav_vehicle.h"
#include "param_table.h"
#include "run_setup.h"
#include "sim_extras.h"

struct Rig {
    QuadParams qp;  RunSetup rs;  geo::Origin home;
    HalSim hal;  Flight flight;  MemWire wire;  MavVehicle veh;  GcsLink gcs;
    // checks = false: the older tests arm with no GPS, so only the barometer is required there
    static Params make_params(const QuadParams& qp, const Cfg& cfg, const RunSetup& rs, bool checks) {
        Params fp;  fp.mag_mount = rs.mag_mount;  fp.arm_check = checks ? 1.0 : 0.0;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
        fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;  fp.start_armed = false;
        return fp;
    }
    Rig(const Cfg& cfg, const Cfg& sim_cfg, const std::string& params_path = "", bool gps = false, bool checks = false)
        : qp(QuadParams::from_cfg(cfg)), rs(RunSetup::from_cfgs(cfg, sim_cfg)), hal(qp, rs),
          flight(make_params(qp, cfg, rs, checks)), veh(wire.a, 1, params_path), gcs(wire.b) {
        home.lat_deg = sim_cfg.num("gps.origin_lat_deg");  home.lon_deg = sim_cfg.num("gps.origin_lon_deg");  home.alt_m = sim_cfg.num("gps.origin_alt_m");
        hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
        hal.sim().set_motor_speed_to(0);
        if (gps) hal.enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);
    }
    double battery_pct = -1;                      // >= 0: the power module reports this many percent left (instead of the simulator's)
    // run for `seconds` of drone time; the drone is held level, the throttle is the height loop's business
    void run(double seconds, double roll_cmd = 0, bool serve = true) {
        const int ticks = (int)(seconds * 400);
        for (int k = 0; k < ticks; ++k) {
            flight.set_attitude_target(0, roll_cmd, 0, 0);
            hal.tick();  flight.step(hal);
            if (serve) { LinkExtras x = extras_from_sim(hal, home, qp);  if (battery_pct >= 0) { x.volts = 14.8;  x.remaining_pct = battery_pct; }  veh.service(flight, hal, x); }
            gcs.poll(hal.now_us());
        }
    }
    // send a command and run a little so the answer comes back; returns the ack result (-1 = no answer)
    int ask(void (GcsLink::*cmd)()) {
        const long before = gcs.last_ack().serial;
        (gcs.*cmd)();  run(0.1);
        return gcs.last_ack().serial > before ? gcs.last_ack().result : -1;
    }
    double truth_m() { return -hal.sim().s.pos.z; }
};
enum { ACCEPTED = 0, TEMP_REJECTED = 1, DENIED = 2, UNSUPPORTED = 3, FAILED = 4 };    // MAV_RESULT

int main() {
    std::puts("MAVLink link checks");
    const Cfg cfg(CFG_PATH), sim_cfg(SIM_CFG_PATH);
    const std::string tmp = "/tmp/test_flight_params.cfg";
    std::remove(tmp.c_str());

    { // 1) the streams, and how often
        Rig r(cfg, sim_cfg);
        r.run(0.05);
        r.run(10.0);
        const VehicleState& s = r.gcs.state();
        std::printf("        (10 s: %ld heartbeats, %ld attitude, %ld position, %ld status)\n", s.n_heartbeat, s.n_attitude, s.n_position, s.n_sys);
        CHECK(s.seen && s.sysid == 1, "a heartbeat arrives, from vehicle number 1");
        CHECK(s.n_heartbeat >= 10 && s.n_heartbeat <= 11, "heartbeat: once a second");
        CHECK(s.n_attitude >= 99 && s.n_attitude <= 102, "attitude: ten times a second");
        CHECK(s.n_position >= 49 && s.n_position <= 52, "position: five times a second");
        CHECK(s.n_sys >= 19 && s.n_sys <= 22, "status: twice a second");
        CHECK(!s.armed, "it starts disarmed");
        CHECK(r.gcs.link_ok(r.hal.now_us()), "the ground station says the link is good");
        CHECK(r.veh.bad_packets() == 0 && r.gcs.bad_packets() == 0, "nothing arrived damaged");
        // a drone standing on its feet: level, and the battery numbers it was given
        const Euler e0 = to_euler(r.flight.estimator().attitude());
        CHECK(std::fabs(s.pitch - e0.pitch) < 0.02 && std::fabs(s.roll - e0.roll) < 0.02, "on the ground it reports the attitude the drone believes");
        CHECK(s.rel_alt_m < 0.3 && s.rel_alt_m > -0.3, "and about zero above where it started");
        // the position: the flight origin from the config file, to within a few metres
        CHECK(std::fabs(s.lat_deg - r.home.lat_deg) < 1e-4 && std::fabs(s.lon_deg - r.home.lon_deg) < 1e-4, "its position is at the take-off spot on the map");
    }
    { // 2) arming: refused until the barometer is ready, then allowed; and told so in words
        Rig r(cfg, sim_cfg);
        r.run(0.05);
        int a = r.ask(&GcsLink::arm);
        CHECK(a == TEMP_REJECTED, "asked to arm at once, before the barometer has settled: not now");
        CHECK(!r.flight.armed(), "and it did not arm");
        r.run(4.0);
        a = r.ask(&GcsLink::arm);
        CHECK(a == ACCEPTED && r.flight.armed(), "a few seconds later it arms");
        r.run(1.2);
        CHECK(r.gcs.state().armed, "and the heartbeat says armed");
        bool saw_armed = false, saw_prearm = false;
        for (auto& l : r.gcs.log()) { if (l == "Armed") saw_armed = true;  if (l.find("PreArm") != std::string::npos) saw_prearm = true; }
        CHECK(saw_armed && saw_prearm, "it said why it refused, and that it armed");
    }
    { // 3) take off, hold, refuse to disarm in the air, land by itself
        Rig r(cfg, sim_cfg);
        r.run(4.0);
        const long before = r.gcs.last_ack().serial;  r.gcs.takeoff(5);  r.run(0.1);
        CHECK(r.gcs.last_ack().serial > before && r.gcs.last_ack().result == TEMP_REJECTED, "take off before arming: refused");
        CHECK(r.ask(&GcsLink::arm) == ACCEPTED, "arm");
        r.gcs.takeoff(5);  r.run(0.1);
        CHECK(r.gcs.last_ack().command == 22 && r.gcs.last_ack().result == ACCEPTED, "take off to 5 m: accepted");
        r.run(9.0);
        const VehicleState& s = r.gcs.state();
        std::printf("        (9 s after take off: ground station sees %.2f m, really %.2f m, mode %s)\n", s.rel_alt_m, r.truth_m(), GcsLink::mode_name(s.custom_mode));
        CHECK(std::fabs(r.truth_m() - 5.0) < 0.6, "the drone really is about 5 m up");
        CHECK(std::fabs(s.rel_alt_m - 5.0) < 0.5, "and the ground station is told it is about 5 m up");
        CHECK(std::string(GcsLink::mode_name(s.custom_mode)) == "hold height", "and that it is holding height");
        CHECK(std::fabs(s.vd) < 0.5, "climb rate is about zero");
        CHECK(r.ask(&GcsLink::arm) == ACCEPTED, "arm again while armed: harmless");
        const long b2 = r.gcs.last_ack().serial;  r.gcs.disarm();  r.run(0.1);
        CHECK(r.gcs.last_ack().serial > b2 && r.gcs.last_ack().result == DENIED && r.flight.armed(), "disarm in the air: refused, motors keep running");
        r.gcs.land();  r.run(25.0);
        CHECK(!r.flight.armed() && r.flight.mode() == Flight::Mode::Landed, "land: it comes down, notices it is down, and disarms");
        CHECK(!r.gcs.state().armed, "and the ground station sees that");
        bool saw_landed = false;  for (auto& l : r.gcs.log()) if (l == "Landed") saw_landed = true;
        CHECK(saw_landed, "and was told 'Landed'");
    }
    { // 4) the attitude it sends is the attitude it believes
        Rig r(cfg, sim_cfg);
        r.run(4.0);  r.ask(&GcsLink::arm);  r.gcs.takeoff(8);  r.run(8.0);
        r.run(1.5, 0.2);                                     // lean 0.2 rad (11 degrees) to the right
        const Euler e = to_euler(r.flight.estimator().attitude());
        std::printf("        (leaning: the drone believes roll %.3f rad, the ground station shows %.3f)\n", e.roll, r.gcs.state().roll);
        CHECK(e.roll > 0.1, "it really is leaning");
        CHECK(std::fabs(r.gcs.state().roll - e.roll) < 0.02, "the ground station shows the same lean, to within 0.02 rad");
        std::printf("        (heading: drone %.2f deg, ground station %.2f deg)\n", e.yaw * 180 / M_PI, r.gcs.state().heading_deg);
        double dh = std::fabs(r.gcs.state().heading_deg - e.yaw * 180 / M_PI);  dh = std::fmod(dh, 360.0);  if (dh > 180) dh = 360 - dh;   // 359.99 and 0.00 are the same heading
        CHECK(dh < 2.0, "and the same heading");
    }
    { // 5) the numbers: ask for the list, change one, be refused for a silly one, save, load
        std::remove(tmp.c_str());
        Rig r(cfg, sim_cfg, tmp);
        r.run(0.5);
        r.gcs.request_params();  r.run(1.0);
        int n;  param_table(n);
        std::printf("        (%zu of %d parameters received)\n", r.gcs.params().size(), n);
        CHECK((int)r.gcs.params().size() == n && r.gcs.params_expected() == n, "the whole list arrives, every name once");
        auto value = [&](const char* name) { for (auto& p : r.gcs.params()) if (p.name == name) return (double)p.value;  return -999.0; };
        CHECK(std::fabs(value("RATE_RLL_P") - r.flight.params().rate.roll_rate_p) < 1e-6, "the value shown is the value in use");
        r.gcs.set_param("RATE_RLL_P", 0.05f);  r.run(0.2);
        CHECK(std::fabs(r.flight.params().rate.roll_rate_p - 0.05) < 1e-6 && std::fabs(value("RATE_RLL_P") - 0.05) < 1e-6, "a change is applied and confirmed");
        r.gcs.set_param("RATE_RLL_P", -1.0f);  r.run(0.2);
        CHECK(std::fabs(r.flight.params().rate.roll_rate_p - 0.05) < 1e-6 && std::fabs(value("RATE_RLL_P") - 0.05) < 1e-6, "a negative gain is refused, and the answer is the old value");
        r.gcs.set_param("RATE_RLL_P", NAN);  r.run(0.2);
        CHECK(std::fabs(r.flight.params().rate.roll_rate_p - 0.05) < 1e-6, "'not a number' is refused too");
        r.gcs.set_param("NO_SUCH_THING", 1.0f);  r.run(0.2);
        CHECK((int)r.gcs.params().size() == n, "an unknown name changes nothing");
        r.gcs.set_param("HGT_P", 1.4f);  r.run(0.1);
        r.gcs.save_params();  r.run(0.2);
        CHECK(r.gcs.last_ack().command == 245 && r.gcs.last_ack().result == ACCEPTED, "save: accepted");
        Params fresh;  const int applied = params_load(fresh, tmp);
        CHECK(applied == n - 1 && std::fabs(fresh.rate.roll_rate_p - 0.05) < 1e-6 && std::fabs(fresh.height.height_p - 1.4) < 1e-6, "a fresh start reads the saved numbers back (all but HOVER_THR, which is always worked out afresh)");
        Rig no_path(cfg, sim_cfg);
        no_path.run(0.5);  no_path.gcs.save_params();  no_path.run(0.2);
        CHECK(no_path.gcs.last_ack().result == FAILED, "with nowhere to save to, it says so rather than pretending");
    }
    { // 6) a changed gain really changes the flying: the height loop gets slower when its gain is cut
        auto time_to = [&](float hgt_p) {
            Rig r(cfg, sim_cfg);  r.run(4.0);  r.ask(&GcsLink::arm);
            r.gcs.set_param("HGT_P", hgt_p);  r.run(0.1);
            r.gcs.takeoff(3);
            for (int k = 0; k < 20 * 400; ++k) { r.run(0.0025);  if (r.truth_m() > 2.5) return k / 400.0; }
            return 99.0;
        };
        const double fast = time_to(1.0f), slow = time_to(0.3f);
        std::printf("        (to 3 m: gain 1.0 takes %.1f s, gain 0.3 takes %.1f s)\n", fast, slow);
        CHECK(slow > fast + 0.5, "a lower height gain, set over the link, makes the climb visibly slower");
    }
    { // 7) rubbish on the wire, a command meant for somebody else, and a dead link
        Rig r(cfg, sim_cfg);
        r.run(4.0);
        const uint8_t junk[] = {0xFD, 0x09, 0x00, 0x00, 0x05, 0x01, 0x01, 0x00, 0x00, 0x00, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0xAA, 0xBB, 0x55, 0x00, 0xFD, 0xFD, 0xFE};
        r.wire.b_to_a.insert(r.wire.b_to_a.end(), junk, junk + sizeof junk);
        r.run(0.5);
        CHECK(r.ask(&GcsLink::arm) == ACCEPTED, "after a burst of rubbish the next real command still works");
        const long sent_before = r.veh.messages_sent();
        r.run(0.2);
        CHECK(r.veh.messages_sent() > sent_before, "it keeps talking");
        const long t_before = r.gcs.state().n_heartbeat;
        r.run(3.5, 0, false);                                // the drone's link goes quiet for 3.5 s
        CHECK(!r.gcs.link_ok(r.hal.now_us()), "after 3 seconds of silence the ground station declares the link lost");
        CHECK(r.gcs.state().n_heartbeat == t_before, "(no heartbeats arrived meanwhile)");
        r.run(1.2);
        CHECK(r.gcs.link_ok(r.hal.now_us()), "and the link comes back by itself when the drone talks again");
    }
    { // 8) position over the link: hold, fly to a latitude and longitude, GPS lost and back
        Rig nogps(cfg, sim_cfg);
        nogps.run(4.0);  nogps.ask(&GcsLink::arm);
        CHECK(nogps.ask(&GcsLink::hold_position) == TEMP_REJECTED, "without a GPS, 'hold position' is answered 'not now'");
        bool said = false;  for (auto& l : nogps.gcs.log()) if (l.find("GPS") != std::string::npos) said = true;
        CHECK(said, "and it says why");

        Rig r(cfg, sim_cfg, "", true);
        r.run(8.0);
        CHECK(r.ask(&GcsLink::arm) == ACCEPTED, "arm (the GPS has a fix by now)");
        r.gcs.takeoff(5);  r.run(14.0);
        const VehicleState& s = r.gcs.state();
        CHECK(s.gps_ok, "the ground station is told the GPS is good");
        CHECK(std::string(GcsLink::pos_name(s.custom_mode)) == "holding position", "and that the drone is holding its position (by itself, after take off)");
        CHECK(s.have_home && std::fabs(s.home_lat_deg - r.home.lat_deg) < 2e-5 && std::fabs(s.home_lon_deg - r.home.lon_deg) < 2e-5, "it tells where (0, 0) of its map is on earth (within 2 m of the config's start)");
        double npd, epd;  geo::metres_per_degree(s.home_lat_deg, npd, epd);
        const double home_lat = s.home_lat_deg, home_lon = s.home_lon_deg;
        // fly 30 m north
        const long a0 = r.gcs.last_ack().serial;
        r.gcs.go_to(home_lat + 30.0 / npd, home_lon, 8.0f);  r.run(0.2);
        CHECK(r.gcs.last_ack().serial > a0 && r.gcs.last_ack().command == 192 && r.gcs.last_ack().result == ACCEPTED, "fly to a latitude and longitude: accepted");
        r.run(1.0);
        CHECK(r.gcs.state().have_target && std::fabs((r.gcs.state().target_lat_deg - home_lat) * npd - 30.0) < 0.5, "the drone reports the spot it is flying to");
        CHECK(std::string(GcsLink::pos_name(r.gcs.state().custom_mode)) == "going to a spot", "and that it is going");
        r.run(25.0);
        std::printf("        (flew 30 m north: really at north %.2f east %.2f, height %.2f; the ground station sees %.2f m north)\n",
                    r.hal.sim().s.pos.x, r.hal.sim().s.pos.y, r.truth_m(), (r.gcs.state().lat_deg - home_lat) * npd);
        CHECK(std::hypot(r.hal.sim().s.pos.x - 30, r.hal.sim().s.pos.y) < 2.0, "it is there, within 2 m");
        CHECK(std::fabs((r.gcs.state().lat_deg - home_lat) * npd - 30.0) < 2.0, "and the ground station sees it there");
        CHECK(std::fabs(r.truth_m() - 8.0) < 0.7, "the height asked for with it (8 m) was taken too");
        CHECK(std::string(GcsLink::pos_name(r.gcs.state().custom_mode)) == "holding position", "having arrived it holds");
        // refusals
        long b = r.gcs.last_ack().serial;
        r.gcs.go_to(home_lat + 5000.0 / npd, home_lon);  r.run(0.2);
        CHECK(r.gcs.last_ack().serial > b && r.gcs.last_ack().result == DENIED, "a spot 5 km away is refused");
        b = r.gcs.last_ack().serial;  r.gcs.go_to(200.0, 0.0);  r.run(0.2);
        CHECK(r.gcs.last_ack().serial > b && r.gcs.last_ack().result == DENIED, "a latitude that does not exist is refused");
        // GPS lost and back
        r.hal.disable_gps();  r.run(3.0);
        CHECK(!r.gcs.state().gps_ok, "GPS lost: the ground station is told");
        bool lost = false;  for (auto& l : r.gcs.log()) if (l == "GPS: lost") lost = true;
        CHECK(lost, "in words too");
        r.hal.enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), r.rs.seed);  r.run(3.0);
        CHECK(r.gcs.state().gps_ok, "GPS back: told again");
        // landing, then a go-to on the ground is refused
        r.gcs.land();  r.run(25.0);
        b = r.gcs.last_ack().serial;  r.gcs.go_to(home_lat, home_lon);  r.run(0.2);
        CHECK(!r.flight.armed() && r.gcs.last_ack().serial > b && r.gcs.last_ack().result == DENIED, "after landing, a go-to is refused (motors are off)");
    }
    { // 9) missions over the link: upload, read back, start, watch, refusals, clear
        Rig r(cfg, sim_cfg, "", true);
        r.run(8.0);  r.ask(&GcsLink::arm);  r.gcs.takeoff(5);  r.run(14.0);
        const VehicleState& s = r.gcs.state();
        const double hl = s.home_lat_deg, ho = s.home_lon_deg;
        double npd, epd;  geo::metres_per_degree(hl, npd, epd);
        auto W = [&](double n, double e, float h, float hold = 0, bool land = false) {
            Waypoint w;  w.lat_deg = hl + n / npd;  w.lon_deg = ho + e / epd;  w.height_m = h;  w.hold_s = hold;  w.land = land;  return w; };
        auto up = [&](const std::vector<Waypoint>& w) { r.gcs.upload_mission(w);  r.run(1.5);  return r.gcs.mission().last_result; };
        auto has_text = [&](const std::string& t) { for (auto& l : r.gcs.log()) if (l.find(t) != std::string::npos) return true;  return false; };
        enum { M_OK = 0, M_NO_SPACE = 4, M_INVALID = 5, M_P1 = 6, M_P7 = 12, M_DENIED = 14 };      // MAV_MISSION_RESULT

        const std::vector<Waypoint> sq = {W(20, 0, 6), W(20, 20, 6, 1), W(0, 20, 6), W(0, 0, 6)};
        CHECK(up(sq) == M_OK && r.gcs.mission().phase == MissionLink::Idle, "upload four items: the drone answers 'accepted'");
        CHECK(r.flight.mission().size() == 4 && has_text("Mission stored: 4 items"), "they are stored on the drone, and it says so");
        r.gcs.download_mission();  r.run(1.5);
        const auto& back = r.gcs.mission().items;
        bool same = back.size() == 4;
        for (size_t i = 0; same && i < 4; ++i)
            same = std::fabs(back[i].lat_deg - sq[i].lat_deg) < 2e-7 && std::fabs(back[i].lon_deg - sq[i].lon_deg) < 2e-7 && back[i].height_m == sq[i].height_m && back[i].hold_s == sq[i].hold_s && !back[i].land;
        CHECK(same && r.gcs.mission().download_serial == 1, "downloading it gives back exactly what was sent");

        const long a0 = r.gcs.last_ack().serial;
        r.gcs.start_mission();  r.run(0.3);
        CHECK(r.gcs.last_ack().serial > a0 && r.gcs.last_ack().command == 300 && r.gcs.last_ack().result == ACCEPTED, "start mission: accepted");
        r.run(1.0);                                          // heartbeats come once a second
        CHECK(((r.gcs.state().custom_mode >> 16) & 1) == 1, "the heartbeat says a mission is running");
        CHECK(up({W(1, 1, 5)}) == M_DENIED, "a new upload while one is running is refused");
        r.run(1.0);
        CHECK(r.gcs.mission().state == 3 && r.gcs.mission().total == 4, "and MISSION_CURRENT says: active, four items");
        double t = 0;  while (t < 80 && ((r.gcs.state().custom_mode >> 16) & 1)) { r.run(0.1);  t += 0.1; }
        r.run(2.0);
        std::printf("        (mission flown in %.1f s: reached %ld items, last %d; at north %.2f east %.2f, height %.2f)\n",
                    t, r.gcs.mission().reached_serial, r.gcs.mission().reached_seq, r.hal.sim().s.pos.x, r.hal.sim().s.pos.y, r.truth_m());
        CHECK(r.gcs.mission().reached_serial == 4 && r.gcs.mission().reached_seq == 3, "the ground station was told each item as it was reached");
        CHECK(has_text("Mission: finished") && r.gcs.mission().state == 5, "'finished' in words and in MISSION_CURRENT");
        CHECK(std::hypot(r.hal.sim().s.pos.x, r.hal.sim().s.pos.y) < 2.0, "it ended over the last item");

        // bad lists: nothing is stored, the reason is given
        CHECK(up({W(5, 5, 200)}) == M_P7 && r.flight.mission().size() == 4, "an item 200 m high: refused (z), the old mission stays");
        CHECK(up({W(5, 5, 5, -1)}) == M_P1, "a negative wait: refused (param1)");
        CHECK(up({W(0, 0, 5, 0, true), W(5, 5, 5)}) == M_INVALID, "a landing that is not the last item: refused");
        std::vector<Waypoint> many(MISSION_MAX + 1, W(5, 5, 5));
        CHECK(up(many) == M_NO_SPACE, "more than 50 items: refused, no space");
        CHECK(r.flight.mission().size() == 4, "none of that disturbed the stored mission");
        CHECK(!r.flight.mission_running(), "(and nothing is flying)");

        // a mission that ends with a landing
        CHECK(up({W(10, 0, 5), W(10, 10, 5, 0, true)}) == M_OK, "upload: fly to a point, then land at another");
        r.gcs.start_mission();  r.run(0.3);
        t = 0;  while (t < 80 && r.flight.armed()) { r.run(0.1);  t += 0.1; }
        std::printf("        (landed after %.1f s at north %.2f east %.2f)\n", t, r.hal.sim().s.pos.x, r.hal.sim().s.pos.y);
        CHECK(!r.flight.armed() && std::hypot(r.hal.sim().s.pos.x - 10, r.hal.sim().s.pos.y - 10) < 2.0, "it lands at the landing point and the motors stop");

        // clear, and starting with nothing
        r.gcs.clear_mission();  r.run(0.5);
        CHECK(r.gcs.mission().last_result == M_OK && r.flight.mission().empty(), "clear: the drone's list is empty");
        const long a1 = r.gcs.last_ack().serial;
        r.gcs.start_mission();  r.run(0.3);
        CHECK(r.gcs.last_ack().serial > a1 && r.gcs.last_ack().result == DENIED, "start with nothing to fly (and the motors off): refused");

        // nobody answers: the ground station gives up after a few tries
        Rig dead(cfg, sim_cfg, "", true);
        dead.run(1.0);  dead.gcs.upload_mission({W(1, 1, 5)});
        for (int i = 0; i < 70; ++i) dead.run(0.1, 0, false);                    // the drone's link is not being served
        CHECK(dead.gcs.mission().phase == MissionLink::Idle && dead.gcs.mission().last_result == -2, "if the drone never answers it gives up after about six seconds");
    }
    { // 10) arming checks over the link: the refusal says why, and 'ready to arm' is reported
        Rig r(cfg, sim_cfg, "", true, true);
        r.run(1.0);
        auto has_text = [&](const std::string& t) { for (auto& l : r.gcs.log()) if (l.find(t) != std::string::npos) return true;  return false; };
        CHECK(r.ask(&GcsLink::arm) == TEMP_REJECTED && !r.gcs.state().prearm_ok, "one second after power-up: refused 'not now', and the ground station sees 'not ready'");
        CHECK(has_text("PreArm:"), "with a reason in words");
        r.run(12.0);
        CHECK(r.gcs.state().prearm_ok && has_text("Ready to arm"), "after the barometer, GPS fix and compass settle: 'ready to arm' is reported");
        CHECK(r.ask(&GcsLink::arm) == ACCEPTED, "and arming works");
        r.gcs.takeoff(5);  r.run(14.0);
        r.hal.disable_gps();  r.run(18.0);
        bool fs = false;  for (auto& l : r.gcs.log()) if (l == "Failsafe: GPS lost, landing") fs = true;
        CHECK(fs, "GPS gone for 15 s while holding position: 'Failsafe: GPS lost, landing' is announced");
        r.run(30.0);
        CHECK(!r.flight.armed() && r.truth_m() < 0.5, "and the drone came down by itself");

        Rig nog(cfg, sim_cfg, "", false, true);
        nog.run(12.0);
        CHECK(nog.ask(&GcsLink::arm) == TEMP_REJECTED, "with no GPS fitted, arming is refused");
        bool gps_said = false;  for (auto& l : nog.gcs.log()) if (l.find("PreArm: waiting for a GPS fix") != std::string::npos) gps_said = true;
        CHECK(gps_said, "and the reason is the GPS");

        Rig low(cfg, sim_cfg, "", true, true);
        low.run(12.0);
        low.battery_pct = 10;  low.run(1.5);
        const int lowres = low.ask(&GcsLink::arm);  std::printf("        (arm on a 10 %% battery: answer %d)\n", lowres);
        CHECK(lowres == TEMP_REJECTED, "a nearly empty battery (10 %): arming refused");
        bool batt = false;  for (auto& l : low.gcs.log()) if (l.find("battery low") != std::string::npos) batt = true;
        CHECK(batt, "and it says the battery is the reason");
    }
    { // 11) failsafes over the link: battery warning, the fence refuses far commands, a silent ground station sends the drone home
        auto said = [&](Rig& r, const std::string& t) { for (auto& l : r.gcs.log()) if (l.find(t) != std::string::npos) return true;  return false; };
        Rig r(cfg, sim_cfg, "", true, true);
        r.run(12.0);
        CHECK(r.ask(&GcsLink::arm) == ACCEPTED, "(armed)");
        r.gcs.takeoff(70);  r.run(0.3);
        CHECK(r.gcs.last_ack().result == DENIED && said(r, "above the fence height"), "a takeoff to 70 m is refused (the height limit is 50 m)");
        r.gcs.takeoff(5);  r.run(14.0);
        r.gcs.go_to(r.home.lat_deg + 150.0 / 111320.0, r.home.lon_deg);  r.run(0.3);
        CHECK(r.gcs.last_ack().result == DENIED && said(r, "outside the fence"), "a go-to 150 m away is refused (the fence is 100 m)");
        r.gcs.go_to(r.home.lat_deg + 30.0 / 111320.0, r.home.lon_deg);  r.run(20.0);
        CHECK(r.truth_m() > 3, "(a go-to 30 m away is accepted and flown)");
        r.gcs.set_heartbeat(false);  r.run(9.0);
        CHECK(said(r, "Failsafe: link lost, returning home"), "ground station silent for 5 s: 'Failsafe: link lost, returning home'");
        r.run(40.0);
        CHECK(!r.flight.armed() && r.truth_m() < 0.5, "the drone flew home and landed by itself");

        Rig b(cfg, sim_cfg, "", true, true);
        b.run(12.0);  b.ask(&GcsLink::arm);  b.gcs.takeoff(5);  b.run(12.0);
        b.battery_pct = 15;  b.run(1.5);
        CHECK(said(b, "Battery low: 15"), "a battery at 15 %: 'Battery low: 15 %' is announced");
        CHECK(b.flight.mode() != Flight::Mode::Landing, "but it keeps flying");
        b.battery_pct = 8;  b.run(1.5);
        CHECK(said(b, "Failsafe: battery critical"), "at 8 %: 'Failsafe: battery critical, landing'");
        b.run(30.0);
        CHECK(!b.flight.armed(), "and it lands");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
