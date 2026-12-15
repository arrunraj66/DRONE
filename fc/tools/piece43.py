#!/usr/bin/env python3
# piece 43: failsafes: critical battery lands, a silent ground station sends the drone home, the fence stops it. The ground station now says 'I am here' once a second.
# Safe: a file is changed only if every old text is found exactly once; a file that already has the change is skipped.
# Backups are kept next to each file as <name>.bak_piece43.
import sys, shutil
def patch(path, edits, done_mark):
    s = open(path).read()
    if done_mark in s:
        print(path, ": already applied, skipped"); return
    for old, new in edits:
        n = s.count(old)
        if n != 1:
            print(path, ": expected 1 match, found", n, "for:", old[:70].replace("\n", " ")); sys.exit(1)
    for old, new in edits: s = s.replace(old, new)
    shutil.copy(path, path + ".bak_piece43")
    open(path, "w").write(s)
    print(path, ": patched (", len(edits), "changes, backup", path + ".bak_piece43)")

patch('vehicle/quad/flight.h', [
 (r'''    double          gps_fs_s = 15.0;        // s: flying by GPS and it has been lost this long: land (0 = never)
    bool            start_armed = true;     // older code and the tests expect the motors live from the start.
''',
  r'''    double          gps_fs_s = 15.0;        // s: flying by GPS and it has been lost this long: land (0 = never)
    double          batt_low_pct = 20;      // %: the link warns below this
    double          batt_crit_pct = 10;     // %: flying and the battery is below this: land now (0 = never)
    double          link_fs_s = 5.0;        // s: the ground station has been silent this long while flying: fly home and land (0 = never)
    double          fence_radius = 100;     // m around the launch point (0 = no limit)
    double          fence_alt = 50;         // m above the ground (0 = no limit)
    bool            start_armed = true;     // older code and the tests expect the motors live from the start.
'''),
 (r'''    long failsafe_serial() const { return failsafe_serial_; }   // counts up each time a failsafe acts (see gps_fs_s)

    // ---- missions (piece 41): fly the list of waypoints one after the other ----
    // Any other command (hold, go to, land, take off, a new height, stick flying, disarm) ends the mission at once.
    enum class MissionStart { Ok, NotArmed, NoGps, Empty, NotFlying, TooFar, BadCompass };
    bool set_mission(const std::vector<Waypoint>& w) {       // refused while one is being flown
''',
  r'''    long failsafe_serial() const { return failsafe_serial_; }   // counts up each time a failsafe acts (see gps_fs_s)
    const char* failsafe_text() const { return failsafe_text_; }   // what the last one did, in words

    // ---- failsafes (piece 43) ----
    // The link tells the flight code two things it cannot know itself: how full the battery is, and how long ago the
    // ground station was last heard. Then: a critical battery lands, a silent ground station sends the drone home
    // (and lands there), and leaving the fence stops the drone where it is.
    void report_battery_pct(double pct) { batt_pct_ = pct; }    // -1 = unknown (then there is no battery failsafe)
    void report_link_age_s(double s)    { link_age_ = s; }      // -1 = the ground station has never been heard (then no link failsafe)
    bool return_home() {                                        // fly back over the launch point, then land
        if (!nav_.healthy()) return false;
        if (!go_to(0, 0)) return false;
        rtl_ = true;  return true;
    }
    bool returning_home() const { return rtl_; }

    // ---- missions (piece 41): fly the list of waypoints one after the other ----
    // Any other command (hold, go to, land, take off, a new height, stick flying, disarm) ends the mission at once.
    enum class MissionStart { Ok, NotArmed, NoGps, Empty, NotFlying, TooFar, BadCompass, OutsideFence };
    bool set_mission(const std::vector<Waypoint>& w) {       // refused while one is being flown
'''),
 (r'''    long failsafe_serial_ = 0;
    std::vector<Waypoint> mission_;
''',
  r'''    long failsafe_serial_ = 0;
    const char* failsafe_text_ = "";
    double batt_pct_ = -1, link_age_ = -1;
    bool rtl_ = false, link_done_ = false, fence_out_ = false;
    std::vector<Waypoint> mission_;
'''),
], done_mark='double          link_fs_s = 5.0;        // s: the ground station has been silent this long while flying: fly home and land (0 = never)')

patch('vehicle/quad/flight.cpp', [
 (r'''            gps_lost_s_ += dt;
            if (gps_lost_s_ > p_.gps_fs_s) { land();  ++failsafe_serial_;  gps_lost_s_ = 0; }
        } else gps_lost_s_ = 0;

''',
  r'''            gps_lost_s_ += dt;
            if (gps_lost_s_ > p_.gps_fs_s) { land();  ++failsafe_serial_;  failsafe_text_ = "GPS lost, landing";  gps_lost_s_ = 0; }
        } else gps_lost_s_ = 0;

        // Failsafe (piece 43): battery nearly empty while flying: land now, while there is still power to do it gently.
        if (p_.batt_crit_pct > 0 && batt_pct_ >= 0 && batt_pct_ < p_.batt_crit_pct && height_m() > 1.0 && mode_ != Mode::Landing) {
            land();  ++failsafe_serial_;  failsafe_text_ = "battery critical, landing";
        }
        // Failsafe: the ground station has gone quiet while flying: fly home and land (once for each silence; it keeps
        // going home even if the link comes back, until a command says otherwise).
        if (link_age_ >= 0 && link_age_ < 1.0) link_done_ = false;
        if (p_.link_fs_s > 0 && link_age_ > p_.link_fs_s && !link_done_ && height_m() > 1.0 && mode_ != Mode::Landing) {
            link_done_ = true;  ++failsafe_serial_;
            if (return_home()) failsafe_text_ = "link lost, returning home";
            else { land();  failsafe_text_ = "link lost, landing"; }
        }
        // Going home: over the launch point, land. (Any other command ends the trip home.)
        if (rtl_ && !(pos_mode_ == PosMode::GoTo && pos_n_ == 0 && pos_e_ == 0)) rtl_ = false;
        if (rtl_ && std::hypot(nav_.north_m(), nav_.east_m()) < p_.wp_radius) { rtl_ = false;  land(); }
        // Fence: leaving the circle or the height limit stops the drone where it is (once for each time it leaves).
        if (armed_ && nav_.healthy() && !rtl_ && mode_ != Mode::Landing) {
            const bool far = p_.fence_radius > 0 && std::hypot(nav_.north_m(), nav_.east_m()) > p_.fence_radius;
            const bool high = p_.fence_alt > 0 && height_m() > p_.fence_alt;
            if ((far || high) && !fence_out_) {
                fence_out_ = true;  ++failsafe_serial_;
                if (far)  { hold_position();  failsafe_text_ = "outside the fence, holding position"; }
                if (high) { hold_height(p_.fence_alt - 1.0);  failsafe_text_ = "above the height limit, coming down"; }
            } else if ((p_.fence_radius <= 0 || std::hypot(nav_.north_m(), nav_.east_m()) < p_.fence_radius - 5.0) && (p_.fence_alt <= 0 || height_m() < p_.fence_alt - 3.0)) fence_out_ = false;   // back well inside (so noise at the line cannot fire it again and again)
        }

'''),
 (r'''        if (!(w.land && w.lat_deg == 0 && w.lon_deg == 0) && std::hypot(n, e) > 2000) return MissionStart::TooFar;
    }
''',
  r'''        if (!(w.land && w.lat_deg == 0 && w.lon_deg == 0) && std::hypot(n, e) > 2000) return MissionStart::TooFar;
        if (!(w.land && w.lat_deg == 0 && w.lon_deg == 0) && ((p_.fence_radius > 0 && std::hypot(n, e) > p_.fence_radius) || (p_.fence_alt > 0 && w.height_m > p_.fence_alt))) return MissionStart::OutsideFence;
    }
'''),
], done_mark='} else if ((p_.fence_radius <= 0 || std::hypot(nav_.north_m(), nav_.east_m()) < p_.fence_radius - 5.0) && (p_.fence_alt <= 0 || height_m() < p_.fence_alt - 3.0)) fence_out_ = false;   // back well inside (so noise at the line cannot fire it again and again)')

patch('CMakeLists.txt', [
 (r'''quad_test(test_prearm hal_sim flight)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
''',
  r'''quad_test(test_prearm hal_sim flight)
quad_test(test_failsafe hal_sim flight)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
'''),
], done_mark='quad_test(test_failsafe hal_sim flight)')

patch('link/param_table.h', [
 (r'''        {"GPS_FS_S",    [](Params& p) { return &p.gps_fs_s;             }, 0, 120},
        {"HOVER_THR",   [](Params& p) { return &p.hover_throttle;       }, 0.05, 0.95},
''',
  r'''        {"GPS_FS_S",    [](Params& p) { return &p.gps_fs_s;             }, 0, 120},
        {"BATT_LOW_PCT",  [](Params& p) { return &p.batt_low_pct;       }, 0, 100},
        {"BATT_CRIT_PCT", [](Params& p) { return &p.batt_crit_pct;      }, 0, 50},
        {"LINK_FS_S",   [](Params& p) { return &p.link_fs_s;            }, 0, 60},
        {"FENCE_RADIUS", [](Params& p) { return &p.fence_radius;        }, 0, 5000},
        {"FENCE_ALT",   [](Params& p) { return &p.fence_alt;            }, 0, 500},
        {"HOVER_THR",   [](Params& p) { return &p.hover_throttle;       }, 0.05, 0.95},
'''),
], done_mark='{"FENCE_RADIUS", [](Params& p) { return &p.fence_radius;        }, 0, 5000},')

patch('link/mav_vehicle.h', [
 (r'''    LinkExtras last_x_;  std::string prev_prearm_ = "?";  long prev_failsafe_ = 0;
    struct Pending { int severity; std::string text; };
''',
  r'''    LinkExtras last_x_;  std::string prev_prearm_ = "?";  long prev_failsafe_ = 0;
    uint64_t last_rx_us_ = 0;  bool rx_seen_ = false, prev_batt_low_ = false;     // when the ground station was last heard
    struct Pending { int severity; std::string text; };
'''),
], done_mark='uint64_t last_rx_us_ = 0;  bool rx_seen_ = false, prev_batt_low_ = false;     // when the ground station was last heard')

patch('link/mav_vehicle.cpp', [
 (r'''
    // ---- 2) a change of state is worth a sentence ----
''',
  r'''
    // ---- the flight code is told what only the link knows: the battery, and how long the ground station has been silent ----
    flight.report_battery_pct(x.remaining_pct);
    flight.report_link_age_s(rx_seen_ ? (double)(now - last_rx_us_) * 1e-6 : -1.0);

    // ---- 2) a change of state is worth a sentence ----
'''),
 (r'''    } else prev_prearm_ = "?";
    if (flight.failsafe_serial() != prev_failsafe_) { prev_failsafe_ = flight.failsafe_serial();  say(MAV_SEVERITY_CRITICAL, "Failsafe: GPS lost, landing"); }
    // missions: an item reached, a mission over, an upload that has gone quiet
''',
  r'''    } else prev_prearm_ = "?";
    if (flight.failsafe_serial() != prev_failsafe_) { prev_failsafe_ = flight.failsafe_serial();  say(MAV_SEVERITY_CRITICAL, std::string("Failsafe: ") + flight.failsafe_text()); }
    {   const bool low = armed && x.remaining_pct >= 0 && x.remaining_pct < flight.params().batt_low_pct;
        if (low && !prev_batt_low_) say(MAV_SEVERITY_WARNING, "Battery low: " + std::to_string((int)x.remaining_pct) + " %");
        prev_batt_low_ = low;
    }
    // missions: an item reached, a mission over, an upload that has gone quiet
'''),
 (r'''    mavlink_message_t m;
    auto out = [&](const mavlink_message_t& mm) {
''',
  r'''    mavlink_message_t m;
    last_rx_us_ = now_us_;  rx_seen_ = true;                // anything from the ground station counts as "still there"
    auto out = [&](const mavlink_message_t& mm) {
'''),
 (r'''            else if (!(c.param7 >= 0.5f && c.param7 <= 100.0f)) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Takeoff refused: height must be 0.5 to 100 m"); }
            else { flight.takeoff_to(c.param7);  result = MAV_RESULT_ACCEPTED; }
''',
  r'''            else if (!(c.param7 >= 0.5f && c.param7 <= 100.0f)) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Takeoff refused: height must be 0.5 to 100 m"); }
            else if (flight.params().fence_alt > 0 && c.param7 > flight.params().fence_alt) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Takeoff refused: above the fence height"); }
            else { flight.takeoff_to(c.param7);  result = MAV_RESULT_ACCEPTED; }
'''),
 (r'''            case Flight::MissionStart::BadCompass: result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Mission refused: compass not trusted");  break;
            case Flight::MissionStart::TooFar:    result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: a point is over 2 km away");  break;
''',
  r'''            case Flight::MissionStart::BadCompass: result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Mission refused: compass not trusted");  break;
            case Flight::MissionStart::OutsideFence: result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: a point is outside the fence");  break;
            case Flight::MissionStart::TooFar:    result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: a point is over 2 km away");  break;
'''),
 (r'''                if (std::hypot(n, e) > 2000) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: over 2 km from home"); }
                else if (flight.go_to(n, e)) {
''',
  r'''                if (std::hypot(n, e) > 2000) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: over 2 km from home"); }
                else if (flight.params().fence_radius > 0 && std::hypot(n, e) > flight.params().fence_radius) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: outside the fence"); }
                else if (flight.go_to(n, e)) {
'''),
], done_mark='else if (flight.params().fence_radius > 0 && std::hypot(n, e) > flight.params().fence_radius) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: outside the fence"); }')

patch('link/mav_gcs.h', [
 (r'''    explicit GcsLink(Transport& wire) : wire_(wire) {}
    void poll(uint64_t now_us);                          // read everything that has arrived

''',
  r'''    explicit GcsLink(Transport& wire) : wire_(wire) {}
    void poll(uint64_t now_us);                          // read everything that has arrived (and say "I am here" once a second)
    void set_heartbeat(bool on) { hb_on_ = on; }         // tests: go quiet, as if the radio had failed

'''),
 (r'''    MissionLink ms_;
    std::vector<Waypoint> up_;  int tx_next_ = 0, tries_ = 0, dl_count_ = 0;  uint64_t now_us_ = 0, last_tx_us_ = 0;
''',
  r'''    MissionLink ms_;
    bool hb_on_ = true;  uint64_t next_hb_ = 0;
    std::vector<Waypoint> up_;  int tx_next_ = 0, tries_ = 0, dl_count_ = 0;  uint64_t now_us_ = 0, last_tx_us_ = 0;
'''),
], done_mark='void poll(uint64_t now_us);                          // read everything that has arrived (and say "I am here" once a second)')

patch('link/mav_gcs.cpp', [
 (r'''    now_us_ = now_us;
    if (ms_.phase != MissionLink::Idle && now_us - last_tx_us_ > 1000000) {          // no answer for a second: say it again
''',
  r'''    now_us_ = now_us;
    if (hb_on_ && now_us >= next_hb_) {                  // the drone sends itself home when it stops hearing this
        mavlink_message_t hm;
        mavlink_msg_heartbeat_pack_chan(MY_SYS, MY_COMP, CHAN, &hm, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
        send_msg(&hm);  next_hb_ = now_us + 1000000;
    }
    if (ms_.phase != MissionLink::Idle && now_us - last_tx_us_ > 1000000) {          // no answer for a second: say it again
'''),
], done_mark='mavlink_msg_heartbeat_pack_chan(MY_SYS, MY_COMP, CHAN, &hm, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);')

patch('tests/test_mavlink.cpp', [
 (r'''    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
''',
  r'''    }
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
'''),
], done_mark='auto said = [&](Rig& r, const std::string& t) { for (auto& l : r.gcs.log()) if (l.find(t) != std::string::npos) return true;  return false; };')
