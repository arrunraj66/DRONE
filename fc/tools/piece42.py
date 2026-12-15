#!/usr/bin/env python3
# piece 42: arming checks (GPS, compass, level, still, battery), the GPS-lost failsafe, and 'ready to arm' in the ground station.
# Safe: a file is changed only if every old text is found exactly once; a file that already has the change is skipped.
# Backups are kept next to each file as <name>.bak_piece42.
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
    shutil.copy(path, path + ".bak_piece42")
    open(path, "w").write(s)
    print(path, ": patched (", len(edits), "changes, backup", path + ".bak_piece42)")

patch('vehicle/quad/mag_heading.h', [
 (r'''    bool ready() const { return have_; }
    Vec3 field_body_ut() const { return field_body_; }
''',
  r'''    bool ready() const { return have_; }
    uint64_t last_us() const { return last_t_us_; }           // when the newest reading arrived
    Vec3 field_body_ut() const { return field_body_; }
'''),
], done_mark='uint64_t last_us() const { return last_t_us_; }           // when the newest reading arrived')

patch('vehicle/quad/flight.h', [
 (r'''    double          wp_radius = 2.0;        // m: a mission waypoint counts as reached when the drone is this close
    bool            start_armed = true;     // older code and the tests expect the motors live from the start.
''',
  r'''    double          wp_radius = 2.0;        // m: a mission waypoint counts as reached when the drone is this close
    double          arm_check = 1.0;        // 1 = refuse to arm unless GPS, compass, level and still are all fine (0 = bench work, only the barometer is required)
    double          gps_fs_s = 15.0;        // s: flying by GPS and it has been lost this long: land (0 = never)
    bool            start_armed = true;     // older code and the tests expect the motors live from the start.
'''),
 (r'''
    // ---- missions (piece 41): fly the list of waypoints one after the other ----
    // Any other command (hold, go to, land, take off, a new height, stick flying, disarm) ends the mission at once.
    enum class MissionStart { Ok, NotArmed, NoGps, Empty, NotFlying, TooFar };
    bool set_mission(const std::vector<Waypoint>& w) {       // refused while one is being flown
''',
  r'''
    // ---- before arming (piece 42): is the drone fit to fly? First problem found, or Ok ----
    enum class ArmCheck { Ok, NoImu, NoBaro, NotLevel, Moving, NoGps, NoCompass, CompassOff };
    ArmCheck check_arm() const;
    static const char* arm_check_text(ArmCheck c);
    bool compass_ok() const;                                 // a fresh reading, a believable strength, and it agrees with the gyro heading
    double compass_error_rad() const { return yaw_err_; }    // how far the compass and the gyro heading disagree
    long failsafe_serial() const { return failsafe_serial_; }   // counts up each time a failsafe acts (see gps_fs_s)

    // ---- missions (piece 41): fly the list of waypoints one after the other ----
    // Any other command (hold, go to, land, take off, a new height, stick flying, disarm) ends the mission at once.
    enum class MissionStart { Ok, NotArmed, NoGps, Empty, NotFlying, TooFar, BadCompass };
    bool set_mission(const std::vector<Waypoint>& w) {       // refused while one is being flown
'''),
 (r'''    void run_mission(double dt);
    std::vector<Waypoint> mission_;
''',
  r'''    void run_mission(double dt);
    bool imu_ok_ = false;
    uint64_t imu_us_ = 0;                                    // time of the newest IMU sample, armed or not
    double gyro_mag_ = 0, yaw_err_ = 0, gps_lost_s_ = 0;
    long failsafe_serial_ = 0;
    std::vector<Waypoint> mission_;
'''),
], done_mark='double          arm_check = 1.0;        // 1 = refuse to arm unless GPS, compass, level and still are all fine (0 = bench work, only the barometer is required)')

patch('vehicle/quad/flight.cpp', [
 (r'''    ImuSample imu = hal.read_imu();
    est_.update(imu);
    // Compass: the gyro alone cannot know which way is north, and a heading that slowly turns would turn the whole
    // map under the position loops. The first reading sets the heading; later ones pull it gently.
''',
  r'''    ImuSample imu = hal.read_imu();
    est_.update(imu);
    imu_ok_ = imu.valid;
    if (imu.valid) imu_us_ = imu.t_us;
    if (imu.valid) gyro_mag_ = std::sqrt(imu.gyro.x * imu.gyro.x + imu.gyro.y * imu.gyro.y + imu.gyro.z * imu.gyro.z);
    // Compass: the gyro alone cannot know which way is north, and a heading that slowly turns would turn the whole
    // map under the position loops. The first reading sets the heading; later ones pull it gently.
'''),
 (r'''        double err = mag_.heading_rad(e.roll, e.pitch) - e.yaw;
        err = std::remainder(err, 2 * M_PI);                                   // the short way round
        if (!yaw_synced_) { est_.rotate_world(Vec3{0, 0, err}, 0);  yaw_synced_ = true; }
        else if (dtm > 0 && dtm < 0.1) est_.rotate_world(Vec3{0, 0, p_.yaw_gain * err * dtm}, p_.nav.gyro_learn);
    }
    // GPS: position and speed, and a check of the tilt against them (the accelerometer alone cannot see a slow lean)
''',
  r'''        double err = mag_.heading_rad(e.roll, e.pitch) - e.yaw;
        err = std::remainder(err, 2 * M_PI);                                   // the short way round
        if (!yaw_synced_) { est_.rotate_world(Vec3{0, 0, err}, 0);  yaw_synced_ = true;  yaw_err_ = 0; }
        else { yaw_err_ = err;  if (dtm > 0 && dtm < 0.1) est_.rotate_world(Vec3{0, 0, p_.yaw_gain * err * dtm}, p_.nav.gyro_learn); }
    }
    // GPS: position and speed, and a check of the tilt against them (the accelerometer alone cannot see a slow lean)
'''),
 (r'''        if (have_last_ && imu.t_us > last_us_) dt = (double)(imu.t_us - last_us_) * 1e-6;
        last_us_ = imu.t_us;  have_last_ = true;

        // Where does the throttle come from? In Stick mode, from whoever last commanded us. Otherwise the
''',
  r'''        if (have_last_ && imu.t_us > last_us_) dt = (double)(imu.t_us - last_us_) * 1e-6;
        last_us_ = imu.t_us;  have_last_ = true;

        // Failsafe: flying by GPS (a position mode or a mission) and the GPS has been gone too long: come down.
        // The drone has been staying level and holding its height meanwhile, but without a position it cannot go anywhere useful.
        if (p_.gps_fs_s > 0 && (pos_mode_ != PosMode::Off || mission_running_) && !nav_.healthy() && mode_ != Mode::Landing) {
            gps_lost_s_ += dt;
            if (gps_lost_s_ > p_.gps_fs_s) { land();  ++failsafe_serial_;  gps_lost_s_ = 0; }
        } else gps_lost_s_ = 0;

        // Where does the throttle come from? In Stick mode, from whoever last commanded us. Otherwise the
'''),
 (r'''    if (mission_.empty() || first < 0 || first >= (int)mission_.size()) return MissionStart::Empty;
    if (mode_ != Mode::Hold) return MissionStart::NotFlying;          // be in the air and holding a height first
    for (const Waypoint& w : mission_) {
        double n, e;  nav_.to_local(w.lat_deg, w.lon_deg, n, e);
''',
  r'''    if (mission_.empty() || first < 0 || first >= (int)mission_.size()) return MissionStart::Empty;
    if (mode_ != Mode::Hold) return MissionStart::NotFlying;          // be in the air and holding a height first
    if (p_.arm_check > 0.5 && !compass_ok()) return MissionStart::BadCompass;
    for (const Waypoint& w : mission_) {
        double n, e;  nav_.to_local(w.lat_deg, w.lon_deg, n, e);
'''),
 (r'''    ++mission_idx_;  leg_started_ = false;
}
''',
  r'''    ++mission_idx_;  leg_started_ = false;
}

// ---- before arming (piece 42) ----
bool Flight::compass_ok() const {
    if (!mag_.ready() || !yaw_synced_) return false;
    if (imu_us_ > mag_.last_us() && imu_us_ - mag_.last_us() > 1000000) return false;      // no new reading for a second
    const Vec3 f = mag_.field_body_ut();
    const double strength = std::sqrt(f.x * f.x + f.y * f.y + f.z * f.z);
    if (!(strength > 20.0 && strength < 80.0)) return false;                                  // the earth's field is 25 to 65 microtesla
    return std::fabs(yaw_err_) < 0.5;                                                         // about 30 degrees
}

Flight::ArmCheck Flight::check_arm() const {
    if (!imu_ok_ || !est_.ready()) return ArmCheck::NoImu;
    if (!hgt_.ready()) return ArmCheck::NoBaro;
    if (p_.arm_check < 0.5) return ArmCheck::Ok;                      // bench work: only the sensors above are required
    const Euler e = to_euler(est_.attitude());
    if (std::fabs(e.roll) > 0.35 || std::fabs(e.pitch) > 0.35) return ArmCheck::NotLevel;
    if (gyro_mag_ > 0.3) return ArmCheck::Moving;
    if (!nav_.healthy()) return ArmCheck::NoGps;
    if (!mag_.ready() || !yaw_synced_ || (imu_us_ > mag_.last_us() && imu_us_ - mag_.last_us() > 1000000)) return ArmCheck::NoCompass;
    if (!compass_ok()) return ArmCheck::CompassOff;
    return ArmCheck::Ok;
}

const char* Flight::arm_check_text(ArmCheck c) {
    switch (c) {
        case ArmCheck::Ok:         return "ready";
        case ArmCheck::NoImu:      return "gyro and accelerometer not ready";
        case ArmCheck::NoBaro:     return "barometer not ready";
        case ArmCheck::NotLevel:   return "not level (over 20 degrees)";
        case ArmCheck::Moving:     return "moving: keep it still";
        case ArmCheck::NoGps:      return "waiting for a GPS fix";
        case ArmCheck::NoCompass:  return "no compass reading";
        case ArmCheck::CompassOff: return "compass disagrees with the gyro (interference?)";
    }
    return "?";
}
'''),
], done_mark="if (!(strength > 20.0 && strength < 80.0)) return false;                                  // the earth's field is 25 to 65 microtesla")

patch('CMakeLists.txt', [
 (r'''quad_test(test_mission hal_sim flight)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
''',
  r'''quad_test(test_mission hal_sim flight)
quad_test(test_prearm hal_sim flight)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
'''),
], done_mark='quad_test(test_prearm hal_sim flight)')

patch('link/param_table.h', [
 (r'''        {"WP_RADIUS",   [](Params& p) { return &p.wp_radius;            }, 0.5, 20},
        {"HOVER_THR",   [](Params& p) { return &p.hover_throttle;       }, 0.05, 0.95},
''',
  r'''        {"WP_RADIUS",   [](Params& p) { return &p.wp_radius;            }, 0.5, 20},
        {"ARM_CHECK",   [](Params& p) { return &p.arm_check;            }, 0, 1},
        {"GPS_FS_S",    [](Params& p) { return &p.gps_fs_s;             }, 0, 120},
        {"HOVER_THR",   [](Params& p) { return &p.hover_throttle;       }, 0.05, 0.95},
'''),
], done_mark='{"GPS_FS_S",    [](Params& p) { return &p.gps_fs_s;             }, 0, 120},')

patch('link/mav_vehicle.h', [
 (r'''    void send_msg(const void* mavlink_message);         // a mavlink_message_t, kept out of this header
    void request_item(int seq);                         // mission upload: "send me item seq"
''',
  r'''    void send_msg(const void* mavlink_message);         // a mavlink_message_t, kept out of this header
    std::string prearm_reason(const Flight& f) const;      // empty = fit to fly
    void request_item(int seq);                         // mission upload: "send me item seq"
'''),
 (r'''    long prev_reached_ = 0;  bool prev_mission_running_ = false;
    struct Pending { int severity; std::string text; };
''',
  r'''    long prev_reached_ = 0;  bool prev_mission_running_ = false;
    LinkExtras last_x_;  std::string prev_prearm_ = "?";  long prev_failsafe_ = 0;
    struct Pending { int severity; std::string text; };
'''),
], done_mark='LinkExtras last_x_;  std::string prev_prearm_ = "?";  long prev_failsafe_ = 0;')

patch('link/mav_vehicle.cpp', [
 (r'''}
void MavVehicle::request_item(int seq) {
''',
  r'''}
std::string MavVehicle::prearm_reason(const Flight& f) const {
    const Flight::ArmCheck c = f.check_arm();
    if (c != Flight::ArmCheck::Ok) return Flight::arm_check_text(c);
    if (f.params().arm_check > 0.5 && last_x_.remaining_pct >= 0 && last_x_.remaining_pct < 20) return "battery low (under 20 %)";
    return "";
}
void MavVehicle::request_item(int seq) {
'''),
 (r'''    const uint64_t now = hal.now_us();
    now_us_ = now;
    auto out = [&](const mavlink_message_t& m) {
''',
  r'''    const uint64_t now = hal.now_us();
    now_us_ = now;  last_x_ = x;
    auto out = [&](const mavlink_message_t& m) {
'''),
 (r'''    prev_gps_ok_ = gps_ok;
    // missions: an item reached, a mission over, an upload that has gone quiet
''',
  r'''    prev_gps_ok_ = gps_ok;
    // before arming: say what is missing, and when it all becomes fine (only while on the ground)
    if (!armed) {
        const std::string why = prearm_reason(flight);
        if (why != prev_prearm_) { prev_prearm_ = why;  say(why.empty() ? MAV_SEVERITY_INFO : MAV_SEVERITY_NOTICE, why.empty() ? "Ready to arm" : "Not ready: " + why); }
    } else prev_prearm_ = "?";
    if (flight.failsafe_serial() != prev_failsafe_) { prev_failsafe_ = flight.failsafe_serial();  say(MAV_SEVERITY_CRITICAL, "Failsafe: GPS lost, landing"); }
    // missions: an item reached, a mission over, an upload that has gone quiet
'''),
 (r'''        next_sys_ = now + SYS_US;
        const uint32_t sensors = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE | MAV_SYS_STATUS_SENSOR_GPS;
        const bool baro_ok = flight.height_estimator().ready();
        const uint32_t health = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | (baro_ok ? (uint32_t)MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE : 0u) | (flight.gps_ok() ? (uint32_t)MAV_SYS_STATUS_SENSOR_GPS : 0u);
        mavlink_msg_sys_status_pack_chan(sys, COMP, CHAN, &m, sensors, sensors, health, 0,
''',
  r'''        next_sys_ = now + SYS_US;
        const uint32_t sensors = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE | MAV_SYS_STATUS_SENSOR_GPS | MAV_SYS_STATUS_PREARM_CHECK;
        const bool baro_ok = flight.height_estimator().ready();
        const uint32_t health = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | (baro_ok ? (uint32_t)MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE : 0u) | (flight.gps_ok() ? (uint32_t)MAV_SYS_STATUS_SENSOR_GPS : 0u) | (prearm_reason(flight).empty() ? (uint32_t)MAV_SYS_STATUS_PREARM_CHECK : 0u);
        mavlink_msg_sys_status_pack_chan(sys, COMP, CHAN, &m, sensors, sensors, health, 0,
'''),
 (r'''                if (flight.armed()) result = MAV_RESULT_ACCEPTED;
                else if (!ready) { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "PreArm: barometer not ready"); }
                else { flight.arm();  result = MAV_RESULT_ACCEPTED; }
''',
  r'''                if (flight.armed()) result = MAV_RESULT_ACCEPTED;
                else if (!prearm_reason(flight).empty()) { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "PreArm: " + prearm_reason(flight)); }
                else { flight.arm();  result = MAV_RESULT_ACCEPTED; }
'''),
 (r'''            case Flight::MissionStart::NotFlying: result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Mission refused: take off first");  break;
            case Flight::MissionStart::TooFar:    result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: a point is over 2 km away");  break;
''',
  r'''            case Flight::MissionStart::NotFlying: result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Mission refused: take off first");  break;
            case Flight::MissionStart::BadCompass: result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Mission refused: compass not trusted");  break;
            case Flight::MissionStart::TooFar:    result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: a point is over 2 km away");  break;
'''),
], done_mark='const uint32_t health = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | (baro_ok ? (uint32_t)MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE : 0u) | (flight.gps_ok() ? (uint32_t)MAV_SYS_STATUS_SENSOR_GPS : 0u) | (prearm_reason(flight).empty() ? (uint32_t)MAV_SYS_STATUS_PREARM_CHECK : 0u);')

patch('link/mav_gcs.h', [
 (r'''    float    volts = 0, amps = 0;  int remaining_pct = -1;
    bool     baro_ok = false, gps_ok = false;
    bool     have_home = false;  double home_lat_deg = 0, home_lon_deg = 0, home_alt_m = 0;     // (0, 0) of the drone's map
''',
  r'''    float    volts = 0, amps = 0;  int remaining_pct = -1;
    bool     baro_ok = false, gps_ok = false, prearm_ok = false;     // prearm_ok: the drone says it is fit to arm
    bool     have_home = false;  double home_lat_deg = 0, home_lon_deg = 0, home_alt_m = 0;     // (0, 0) of the drone's map
'''),
], done_mark='bool     baro_ok = false, gps_ok = false, prearm_ok = false;     // prearm_ok: the drone says it is fit to arm')

patch('link/mav_gcs.cpp', [
 (r'''                st_.gps_ok = (s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_GPS) != 0;
                ++st_.n_sys;  break; }
''',
  r'''                st_.gps_ok = (s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_GPS) != 0;
                st_.prearm_ok = (s.onboard_control_sensors_health & MAV_SYS_STATUS_PREARM_CHECK) != 0;
                ++st_.n_sys;  break; }
'''),
], done_mark='st_.prearm_ok = (s.onboard_control_sensors_health & MAV_SYS_STATUS_PREARM_CHECK) != 0;')

patch('gcs/gcs.cpp', [
 (r'''            if (ok) {
                ImGui::SameLine(190);  ImGui::TextColored(s.armed ? amber : grey, s.armed ? "ARMED" : "disarmed");
                ImGui::SameLine(300);  ImGui::Text("%s, %s", GcsLink::mode_name(s.custom_mode), GcsLink::pos_name(s.custom_mode));
''',
  r'''            if (ok) {
                ImGui::SameLine(150);  ImGui::TextColored(s.armed ? amber : (s.prearm_ok ? green : grey), s.armed ? "ARMED" : (s.prearm_ok ? "ready to arm" : "not ready"));
                ImGui::SameLine(300);  ImGui::Text("%s, %s", GcsLink::mode_name(s.custom_mode), GcsLink::pos_name(s.custom_mode));
'''),
], done_mark='ImGui::SameLine(150);  ImGui::TextColored(s.armed ? amber : (s.prearm_ok ? green : grey), s.armed ? "ARMED" : (s.prearm_ok ? "ready to arm" : "not ready"));')

patch('tests/test_mavlink.cpp', [
 (r'''    HalSim hal;  Flight flight;  MemWire wire;  MavVehicle veh;  GcsLink gcs;
    static Params make_params(const QuadParams& qp, const Cfg& cfg, const RunSetup& rs) {
        Params fp;  fp.mag_mount = rs.mag_mount;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
        fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;  fp.start_armed = false;
        return fp;
    }
    Rig(const Cfg& cfg, const Cfg& sim_cfg, const std::string& params_path = "", bool gps = false)
        : qp(QuadParams::from_cfg(cfg)), rs(RunSetup::from_cfgs(cfg, sim_cfg)), hal(qp, rs),
          flight(make_params(qp, cfg, rs)), veh(wire.a, 1, params_path), gcs(wire.b) {
        home.lat_deg = sim_cfg.num("gps.origin_lat_deg");  home.lon_deg = sim_cfg.num("gps.origin_lon_deg");  home.alt_m = sim_cfg.num("gps.origin_alt_m");
''',
  r'''    HalSim hal;  Flight flight;  MemWire wire;  MavVehicle veh;  GcsLink gcs;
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
'''),
 (r'''    }
    // run for `seconds` of drone time; the drone is held level, the throttle is the height loop's business
''',
  r'''    }
    double battery_pct = -1;                      // >= 0: the power module reports this many percent left (instead of the simulator's)
    // run for `seconds` of drone time; the drone is held level, the throttle is the height loop's business
'''),
 (r'''            hal.tick();  flight.step(hal);
            if (serve) veh.service(flight, hal, extras_from_sim(hal, home, qp));
            gcs.poll(hal.now_us());
''',
  r'''            hal.tick();  flight.step(hal);
            if (serve) { LinkExtras x = extras_from_sim(hal, home, qp);  if (battery_pct >= 0) { x.volts = 14.8;  x.remaining_pct = battery_pct; }  veh.service(flight, hal, x); }
            gcs.poll(hal.now_us());
'''),
 (r'''    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
''',
  r'''    }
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
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
'''),
], done_mark='Params fp;  fp.mag_mount = rs.mag_mount;  fp.arm_check = checks ? 1.0 : 0.0;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);')
