#!/usr/bin/env python3
# piece 41: waypoint missions: the flight-side runner, the MAVLink mission upload/download/start, and the mission list and map in gcs.
# Safe: a file is changed only if every old text is found exactly once; a file that already has the change is skipped.
# Backups are kept next to each file as <name>.bak_piece41.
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
    shutil.copy(path, path + ".bak_piece41")
    open(path, "w").write(s)
    print(path, ": patched (", len(edits), "changes, backup", path + ".bak_piece41)")

patch('vehicle/quad/flight.h', [
 (r'''#include "height_est.h"
#include "hal.h"
#include "mag_heading.h"
#include "mixer.h"
''',
  r'''#include "height_est.h"
#include <vector>
#include "hal.h"
#include "mag_heading.h"
#include "mission.h"
#include "mixer.h"
'''),
 (r'''    PosParams       pos;                    // holding a spot / flying to one
    bool            start_armed = true;     // older code and the tests expect the motors live from the start.
''',
  r'''    PosParams       pos;                    // holding a spot / flying to one
    double          wp_radius = 2.0;        // m: a mission waypoint counts as reached when the drone is this close
    bool            start_armed = true;     // older code and the tests expect the motors live from the start.
'''),
 (r'''    void arm()    { armed_ = true;  height_.reset(p_.hover_throttle); }
    void disarm() { armed_ = false;  mode_ = Mode::Stick;  pos_mode_ = PosMode::Off;  auto_hold_ = false; }
    bool armed() const { return armed_; }

    void takeoff_to(double height_m) { arm();  target_m_ = height_m;  mode_ = Mode::TakingOff;  auto_hold_ = true; }   // and stay over the spot, as soon as the GPS is up
    void land()                      { mode_ = Mode::Landing;  landed_still_s_ = 0; }
    void hold_height(double height_m) { target_m_ = height_m;  mode_ = Mode::Hold; }
    void fly_by_stick()              { mode_ = Mode::Stick; }

''',
  r'''    void arm()    { armed_ = true;  height_.reset(p_.hover_throttle); }
    void disarm() { armed_ = false;  mode_ = Mode::Stick;  pos_mode_ = PosMode::Off;  auto_hold_ = false;  mission_running_ = false; }
    bool armed() const { return armed_; }

    void takeoff_to(double height_m) { arm();  target_m_ = height_m;  mode_ = Mode::TakingOff;  auto_hold_ = true;  mission_running_ = false; }   // and stay over the spot, as soon as the GPS is up
    void land()                      { mode_ = Mode::Landing;  landed_still_s_ = 0;  mission_running_ = false; }
    void hold_height(double height_m) { target_m_ = height_m;  mode_ = Mode::Hold;  mission_running_ = false; }
    void fly_by_stick()              { mode_ = Mode::Stick;  mission_running_ = false; }

'''),
 (r'''        if (!nav_.ready()) return false;
        pos_n_ = nav_.north_m();  pos_e_ = nav_.east_m();  pos_mode_ = PosMode::Hold;  pos_ctrl_.reset();  auto_hold_ = false;  return true;
    }
    bool go_to(double north_m, double east_m) {              // fly to a spot (metres north / east of the first GPS fix)
        if (!nav_.ready()) return false;
        pos_n_ = north_m;  pos_e_ = east_m;  pos_mode_ = PosMode::GoTo;  pos_ctrl_.reset();  auto_hold_ = false;  return true;
    }
    void free_position() { pos_mode_ = PosMode::Off;  auto_hold_ = false; }
    PosMode pos_mode() const { return pos_mode_; }
''',
  r'''        if (!nav_.ready()) return false;
        pos_n_ = nav_.north_m();  pos_e_ = nav_.east_m();  pos_mode_ = PosMode::Hold;  pos_ctrl_.reset();  auto_hold_ = false;  mission_running_ = false;  return true;
    }
    bool go_to(double north_m, double east_m) {              // fly to a spot (metres north / east of the first GPS fix)
        if (!nav_.ready()) return false;
        pos_n_ = north_m;  pos_e_ = east_m;  pos_mode_ = PosMode::GoTo;  pos_ctrl_.reset();  auto_hold_ = false;  mission_running_ = false;  return true;
    }
    void free_position() { pos_mode_ = PosMode::Off;  auto_hold_ = false;  mission_running_ = false; }
    PosMode pos_mode() const { return pos_mode_; }
'''),
 (r'''    double dist_to_target() const { return std::hypot(pos_n_ - nav_.north_m(), pos_e_ - nav_.east_m()); }

''',
  r'''    double dist_to_target() const { return std::hypot(pos_n_ - nav_.north_m(), pos_e_ - nav_.east_m()); }

    // ---- missions (piece 41): fly the list of waypoints one after the other ----
    // Any other command (hold, go to, land, take off, a new height, stick flying, disarm) ends the mission at once.
    enum class MissionStart { Ok, NotArmed, NoGps, Empty, NotFlying, TooFar };
    bool set_mission(const std::vector<Waypoint>& w) {       // refused while one is being flown
        if (mission_running_ || (int)w.size() > MISSION_MAX) return false;
        mission_ = w;  return true;
    }
    const std::vector<Waypoint>& mission() const { return mission_; }
    MissionStart start_mission(int first = 0);
    void stop_mission() { if (mission_running_) hold_position(); }          // hold_position() ends it
    bool mission_running() const { return mission_running_; }
    bool mission_completed() const { return mission_done_; }               // the last one ended on its own (not stopped)
    int  mission_index() const { return mission_idx_; }                    // the item being flown to
    long mission_reached_serial() const { return reached_serial_; }        // counts up each time an item is reached
    int  mission_reached_seq() const { return reached_seq_; }

'''),
 (r'''    double             pos_n_ = 0, pos_e_ = 0, roll_cmd_ = 0, pitch_cmd_ = 0, yaw_cmd_ = 0;
    Mode               mode_ = Mode::Stick;
''',
  r'''    double             pos_n_ = 0, pos_e_ = 0, roll_cmd_ = 0, pitch_cmd_ = 0, yaw_cmd_ = 0;
    void run_mission(double dt);
    std::vector<Waypoint> mission_;
    bool               mission_running_ = false, leg_started_ = false, mission_done_ = false;
    int                mission_idx_ = 0, reached_seq_ = 0;
    long               reached_serial_ = 0;
    double             wait_s_ = 0;
    Mode               mode_ = Mode::Stick;
'''),
], done_mark='void takeoff_to(double height_m) { arm();  target_m_ = height_m;  mode_ = Mode::TakingOff;  auto_hold_ = true;  mission_running_ = false; }   // and stay over the spot, as soon as the GPS is up')

patch('vehicle/quad/flight.cpp', [
 (r'''
        // Position: when asked, the roll and pitch come from the position loops (the yaw is still the caller's)
        if (auto_hold_ && nav_.ready() && nav_.healthy()) hold_position();       // first chance after take-off: stay over this spot
        bool pos_now = pos_mode_ != PosMode::Off && nav_.healthy() && est_.ready() && dt > 0;
''',
  r'''
        // Position: when asked, the roll and pitch come from the position loops (the yaw is still the caller's)
        if (mission_running_ && dt > 0) run_mission(dt);
        if (auto_hold_ && nav_.ready() && nav_.healthy()) hold_position();       // first chance after take-off: stay over this spot
        bool pos_now = pos_mode_ != PosMode::Off && nav_.healthy() && est_.ready() && dt > 0;
'''),
 (r'''    hal.write_motors(m);
}
''',
  r'''    hal.write_motors(m);
}

// ---- missions (piece 41) ----
Flight::MissionStart Flight::start_mission(int first) {
    if (!armed_) return MissionStart::NotArmed;
    if (!nav_.healthy()) return MissionStart::NoGps;
    if (mission_.empty() || first < 0 || first >= (int)mission_.size()) return MissionStart::Empty;
    if (mode_ != Mode::Hold) return MissionStart::NotFlying;          // be in the air and holding a height first
    for (const Waypoint& w : mission_) {
        double n, e;  nav_.to_local(w.lat_deg, w.lon_deg, n, e);
        if (!(w.land && w.lat_deg == 0 && w.lon_deg == 0) && std::hypot(n, e) > 2000) return MissionStart::TooFar;
    }
    mission_running_ = true;  mission_done_ = false;  mission_idx_ = first;  leg_started_ = false;  wait_s_ = 0;  auto_hold_ = false;
    return MissionStart::Ok;
}

void Flight::run_mission(double dt) {
    if (!nav_.healthy()) return;                                      // no GPS: wait (the position code keeps it level)
    const Waypoint& w = mission_[mission_idx_];
    if (!leg_started_) {                                              // set the target once per leg
        double n, e;
        if (w.land && w.lat_deg == 0 && w.lon_deg == 0) { n = nav_.north_m();  e = nav_.east_m(); }       // "land right here"
        else nav_.to_local(w.lat_deg, w.lon_deg, n, e);
        pos_n_ = n;  pos_e_ = e;  pos_mode_ = PosMode::GoTo;  pos_ctrl_.reset();
        if (!w.land) target_m_ = std::clamp((double)w.height_m, 0.5, 100.0);
        leg_started_ = true;  wait_s_ = 0;
    }
    const double speed = std::hypot(nav_.vel_n(), nav_.vel_e());
    const bool near = dist_to_target() < (w.land ? 1.0 : p_.wp_radius) && (!w.land || speed < 0.7);
    const bool high = w.land || std::fabs(hgt_.height_m() - target_m_) < 1.0;
    if (!(near && high)) return;
    wait_s_ += dt;
    if (wait_s_ < w.hold_s) return;
    reached_seq_ = mission_idx_;  ++reached_serial_;
    if (w.land) { mission_running_ = false;  mission_done_ = true;  mode_ = Mode::Landing;  landed_still_s_ = 0;  return; }
    if (mission_idx_ + 1 >= (int)mission_.size()) { mission_running_ = false;  mission_done_ = true;  return; }    // the last one: stay there
    ++mission_idx_;  leg_started_ = false;
}
'''),
], done_mark='if (mission_idx_ + 1 >= (int)mission_.size()) { mission_running_ = false;  mission_done_ = true;  return; }    // the last one: stay there')

patch('CMakeLists.txt', [
 (r'''quad_test(test_poshold hal_sim flight)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
''',
  r'''quad_test(test_poshold hal_sim flight)
quad_test(test_mission hal_sim flight)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
'''),
], done_mark='quad_test(test_mission hal_sim flight)')

patch('link/param_table.h', [
 (r'''        {"TILT_MAX",    [](Params& p) { return &p.pos.tilt_max;         }, 0.1, 0.6},
        {"HOVER_THR",   [](Params& p) { return &p.hover_throttle;       }, 0.05, 0.95},
''',
  r'''        {"TILT_MAX",    [](Params& p) { return &p.pos.tilt_max;         }, 0.1, 0.6},
        {"WP_RADIUS",   [](Params& p) { return &p.wp_radius;            }, 0.5, 20},
        {"HOVER_THR",   [](Params& p) { return &p.hover_throttle;       }, 0.05, 0.95},
'''),
], done_mark='{"WP_RADIUS",   [](Params& p) { return &p.wp_radius;            }, 0.5, 20},')

patch('link/mav_vehicle.h', [
 (r'''#include <string>
#include "flight.h"
''',
  r'''#include <string>
#include <vector>
#include "flight.h"
'''),
 (r'''    void say(int severity, const std::string& text);
    Transport& wire_;
''',
  r'''    void say(int severity, const std::string& text);
    void send_msg(const void* mavlink_message);         // a mavlink_message_t, kept out of this header
    void request_item(int seq);                         // mission upload: "send me item seq"
    Transport& wire_;
'''),
 (r'''    int  prev_mode_ = -1, prev_pmode_ = 0;
    struct Pending { int severity; std::string text; };
''',
  r'''    int  prev_mode_ = -1, prev_pmode_ = 0;
    // mission upload in progress (the ground station sends a count, we ask for the items one at a time)
    std::vector<Waypoint> up_;
    bool up_active_ = false;  int up_count_ = 0, up_next_ = 0, up_tries_ = 0, up_sys_ = 0, up_comp_ = 0;
    uint64_t up_last_us_ = 0, now_us_ = 0, next_cur_ = 0;
    long prev_reached_ = 0;  bool prev_mission_running_ = false;
    struct Pending { int severity; std::string text; };
'''),
], done_mark='// mission upload in progress (the ground station sends a count, we ask for the items one at a time)')

patch('link/mav_vehicle.cpp', [
 (r'''
// Heartbeat "custom mode": the height mode in the low byte, the position mode (0 off, 1 hold, 2 going) in the next.
uint32_t custom_mode(const Flight& f) { return (uint32_t)f.mode() | ((uint32_t)f.pos_mode() << 8); }

''',
  r'''
// Heartbeat "custom mode": the height mode in the low byte, the position mode (0 off, 1 hold, 2 going) in the next,
// and bit 16 = a mission is being flown.
uint32_t custom_mode(const Flight& f) { return (uint32_t)f.mode() | ((uint32_t)f.pos_mode() << 8) | ((uint32_t)f.mission_running() << 16); }

'''),
 (r'''
void MavVehicle::service(Flight& flight, Hal& hal, const LinkExtras& x) {
    const uint64_t now = hal.now_us();
    auto out = [&](const mavlink_message_t& m) {
''',
  r'''
void MavVehicle::send_msg(const void* mm) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    wire_.send(buf, mavlink_msg_to_send_buffer(buf, (const mavlink_message_t*)mm));  ++sent_;
}
void MavVehicle::request_item(int seq) {
    mavlink_message_t m;
    mavlink_msg_mission_request_int_pack_chan((uint8_t)sysid_, COMP, CHAN, &m, (uint8_t)up_sys_, (uint8_t)up_comp_, (uint16_t)seq, MAV_MISSION_TYPE_MISSION);
    send_msg(&m);  up_last_us_ = now_us_;
}

void MavVehicle::service(Flight& flight, Hal& hal, const LinkExtras& x) {
    const uint64_t now = hal.now_us();
    now_us_ = now;
    auto out = [&](const mavlink_message_t& m) {
'''),
 (r'''    prev_gps_ok_ = gps_ok;
    have_prev_ = true;  prev_armed_ = armed;  prev_mode_ = mode;
''',
  r'''    prev_gps_ok_ = gps_ok;
    // missions: an item reached, a mission over, an upload that has gone quiet
    if (flight.mission_reached_serial() != prev_reached_) {
        prev_reached_ = flight.mission_reached_serial();
        mavlink_msg_mission_item_reached_pack_chan(sys, COMP, CHAN, &m, (uint16_t)flight.mission_reached_seq());  out(m);
        say(MAV_SEVERITY_INFO, "Mission: reached item " + std::to_string(flight.mission_reached_seq()));
    }
    if (have_prev_ && flight.mission_running() != prev_mission_running_)
        say(MAV_SEVERITY_INFO, flight.mission_running() ? "Mission: started" : (flight.mission_completed() ? "Mission: finished" : "Mission: stopped"));
    prev_mission_running_ = flight.mission_running();
    if (up_active_ && now - up_last_us_ > 1000000) {
        if (++up_tries_ > 5) {
            up_active_ = false;  say(MAV_SEVERITY_WARNING, "Mission upload timed out");
            mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, (uint8_t)up_sys_, (uint8_t)up_comp_, MAV_MISSION_OPERATION_CANCELLED, MAV_MISSION_TYPE_MISSION, 0);  out(m);
        } else request_item(up_next_);                                    // ask again: the answer may have been lost
    }
    have_prev_ = true;  prev_armed_ = armed;  prev_mode_ = mode;
'''),
 (r'''            (int32_t)std::lround(tlat * 1e7), (int32_t)std::lround(tlon * 1e7), (float)talt, 0, 0, 0, 0, 0, 0, 0, 0);
        out(m);
''',
  r'''            (int32_t)std::lround(tlat * 1e7), (int32_t)std::lround(tlon * 1e7), (float)talt, 0, 0, 0, 0, 0, 0, 0, 0);
        out(m);
    }
    if (now >= next_cur_) {                                            // which item is being flown
        next_cur_ = now + 1000000;
        const int total = (int)flight.mission().size();
        const uint8_t state = total == 0 ? MISSION_STATE_NO_MISSION : flight.mission_running() ? MISSION_STATE_ACTIVE
                            : flight.mission_completed() ? MISSION_STATE_COMPLETE : MISSION_STATE_NOT_STARTED;
        mavlink_msg_mission_current_pack_chan(sys, COMP, CHAN, &m, (uint16_t)(flight.mission_running() ? flight.mission_index() : 0), (uint16_t)total, state, 0, 0, 0, 0);
        out(m);
'''),
 (r'''            else { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Hold refused: no GPS position yet"); }
        } else if (c.command == MAV_CMD_PREFLIGHT_STORAGE) {
''',
  r'''            else { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Hold refused: no GPS position yet"); }
        } else if (c.command == MAV_CMD_MISSION_START) {                      // fly the uploaded list
            const int first = (std::isfinite(c.param1) && c.param1 >= 0) ? (int)std::lround(c.param1) : 0;
            switch (flight.start_mission(first)) {
            case Flight::MissionStart::Ok:        result = MAV_RESULT_ACCEPTED;  break;
            case Flight::MissionStart::NotArmed:  result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: not armed");  break;
            case Flight::MissionStart::NoGps:     result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Mission refused: no GPS position yet");  break;
            case Flight::MissionStart::Empty:     result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: nothing to fly");  break;
            case Flight::MissionStart::NotFlying: result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Mission refused: take off first");  break;
            case Flight::MissionStart::TooFar:    result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: a point is over 2 km away");  break;
            }
        } else if (c.command == MAV_CMD_PREFLIGHT_STORAGE) {
'''),
 (r'''        break; }
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST: {
''',
  r'''        break; }
    case MAVLINK_MSG_ID_MISSION_COUNT: {                    // upload starts: "I will send you N items"
        mavlink_mission_count_t c;  mavlink_msg_mission_count_decode(&in, &c);
        if (!mine(c.target_system, c.target_component)) return;
        auto ack = [&](int type) { mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, (uint8_t)type, c.mission_type, 0);  out(m); };
        if (c.mission_type != MAV_MISSION_TYPE_MISSION) { ack(MAV_MISSION_UNSUPPORTED);  break; }      // fences and rally points: not here
        if (flight.mission_running()) { ack(MAV_MISSION_DENIED);  say(MAV_SEVERITY_WARNING, "Mission upload refused: one is running");  break; }
        if (c.count > MISSION_MAX) { ack(MAV_MISSION_NO_SPACE);  say(MAV_SEVERITY_WARNING, "Mission upload refused: too many items");  break; }
        if (c.count == 0) { flight.set_mission({});  ack(MAV_MISSION_ACCEPTED);  break; }
        up_.clear();  up_count_ = c.count;  up_next_ = 0;  up_tries_ = 0;  up_active_ = true;  up_sys_ = in.sysid;  up_comp_ = in.compid;
        request_item(0);
        break; }
    case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
        mavlink_mission_item_int_t it;  mavlink_msg_mission_item_int_decode(&in, &it);
        if (!mine(it.target_system, it.target_component) || !up_active_) return;
        if (it.seq != up_next_) { request_item(up_next_);  break; }       // a repeat or a gap: ask for the one we want
        auto bad = [&](int type) {
            up_active_ = false;
            mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, (uint8_t)type, MAV_MISSION_TYPE_MISSION, 0);  out(m);
            say(MAV_SEVERITY_WARNING, "Mission upload refused: item " + std::to_string(it.seq));
        };
        Waypoint w;  const double lat = it.x * 1e-7, lon = it.y * 1e-7;
        if (it.frame != MAV_FRAME_GLOBAL_RELATIVE_ALT && it.frame != MAV_FRAME_GLOBAL_RELATIVE_ALT_INT) { bad(MAV_MISSION_UNSUPPORTED_FRAME);  break; }
        if (it.command == MAV_CMD_NAV_WAYPOINT) {
            if (!(std::isfinite(it.param1) && it.param1 >= 0 && it.param1 <= 600)) { bad(MAV_MISSION_INVALID_PARAM1);  break; }
            if (!(std::fabs(lat) <= 90 && std::fabs(lon) <= 180 && (it.x != 0 || it.y != 0))) { bad(MAV_MISSION_INVALID_PARAM5_X);  break; }
            if (!(it.z >= 0.5f && it.z <= 100.0f)) { bad(MAV_MISSION_INVALID_PARAM7);  break; }
            w.lat_deg = lat;  w.lon_deg = lon;  w.height_m = it.z;  w.hold_s = it.param1;
        } else if (it.command == MAV_CMD_NAV_LAND) {
            if (it.seq != up_count_ - 1) { bad(MAV_MISSION_INVALID);  break; }                   // landing ends the flight: it must come last
            if (!(std::fabs(lat) <= 90 && std::fabs(lon) <= 180)) { bad(MAV_MISSION_INVALID_PARAM5_X);  break; }
            w.lat_deg = lat;  w.lon_deg = lon;  w.land = true;                                   // 0 and 0: land right here
        } else { bad(MAV_MISSION_UNSUPPORTED);  break; }
        up_.push_back(w);  ++up_next_;  up_tries_ = 0;
        if (up_next_ >= up_count_) {
            up_active_ = false;  flight.set_mission(up_);
            mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, MAV_MISSION_ACCEPTED, MAV_MISSION_TYPE_MISSION, 0);  out(m);
            say(MAV_SEVERITY_INFO, "Mission stored: " + std::to_string(up_.size()) + " items");
        } else request_item(up_next_);
        break; }
    case MAVLINK_MSG_ID_MISSION_REQUEST_LIST: {            // "what is your mission?"
        mavlink_mission_request_list_t r;  mavlink_msg_mission_request_list_decode(&in, &r);
        if (!mine(r.target_system, r.target_component)) return;
        const int n = r.mission_type == MAV_MISSION_TYPE_MISSION ? (int)flight.mission().size() : 0;
        mavlink_msg_mission_count_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, (uint16_t)n, r.mission_type, 0);  out(m);
        break; }
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {             // ... and then one item at a time
        mavlink_mission_request_int_t r;  mavlink_msg_mission_request_int_decode(&in, &r);
        if (!mine(r.target_system, r.target_component)) return;
        const std::vector<Waypoint>& list = flight.mission();
        if (r.mission_type != MAV_MISSION_TYPE_MISSION || r.seq >= list.size()) {
            mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, MAV_MISSION_INVALID_SEQUENCE, r.mission_type, 0);  out(m);
            break;
        }
        const Waypoint& w = list[r.seq];
        const bool cur = flight.mission_running() && flight.mission_index() == (int)r.seq;
        mavlink_msg_mission_item_int_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, r.seq, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            w.land ? MAV_CMD_NAV_LAND : MAV_CMD_NAV_WAYPOINT, cur ? 1 : 0, 1, w.hold_s, 0, 0, NAN,
            (int32_t)std::lround(w.lat_deg * 1e7), (int32_t)std::lround(w.lon_deg * 1e7), w.land ? 0.0f : w.height_m, MAV_MISSION_TYPE_MISSION);
        out(m);
        break; }
    case MAVLINK_MSG_ID_MISSION_CLEAR_ALL: {
        mavlink_mission_clear_all_t c;  mavlink_msg_mission_clear_all_decode(&in, &c);
        if (!mine(c.target_system, c.target_component)) return;
        int type = MAV_MISSION_ACCEPTED;
        if (c.mission_type != MAV_MISSION_TYPE_MISSION && c.mission_type != MAV_MISSION_TYPE_ALL) type = MAV_MISSION_UNSUPPORTED;
        else if (flight.mission_running()) { type = MAV_MISSION_DENIED;  say(MAV_SEVERITY_WARNING, "Clear refused: a mission is running"); }
        else { flight.set_mission({});  up_active_ = false; }
        mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, (uint8_t)type, c.mission_type, 0);  out(m);
        break; }
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST: {
'''),
], done_mark='mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, (uint8_t)up_sys_, (uint8_t)up_comp_, MAV_MISSION_OPERATION_CANCELLED, MAV_MISSION_TYPE_MISSION, 0);  out(m);')

patch('link/mav_gcs.h', [
 (r'''#include <vector>
#include "transport.h"
''',
  r'''#include <vector>
#include "mission.h"
#include "transport.h"
'''),
 (r'''struct ParamEntry { std::string name;  float value = 0;  int index = 0; };
struct AckEntry { int command = 0;  int result = -1;  long serial = 0; };    // serial counts up with every ack
''',
  r'''struct ParamEntry { std::string name;  float value = 0;  int index = 0; };
// the mission as the ground station knows it: what is being sent or fetched, and how it ended
struct MissionLink {
    enum Phase { Idle, Uploading, Downloading } phase = Idle;
    int  last_result = -1;            // MAV_MISSION_RESULT of the last upload / clear: 0 = accepted, -2 = no answer
    long result_serial = 0;           // counts up each time last_result is set
    std::vector<Waypoint> items;      // what the drone said its mission is (after a download)
    long download_serial = 0;         // counts up each time a download finishes
    int  current = 0, total = 0;      // MISSION_CURRENT: the item being flown, and how many items the drone holds
    int  state = 0;                   // MISSION_STATE: 1 no mission, 2 not started, 3 active, 5 complete
    long reached_serial = 0;  int reached_seq = -1;
};
struct AckEntry { int command = 0;  int result = -1;  long serial = 0; };    // serial counts up with every ack
'''),
 (r'''    void go_to(double lat_deg, double lon_deg, float height_m = -1);     // fly to a spot; height < 0 = keep the height
    void request_params();                               // ask for the whole list; they arrive one at a time
''',
  r'''    void go_to(double lat_deg, double lon_deg, float height_m = -1);     // fly to a spot; height < 0 = keep the height
    void upload_mission(const std::vector<Waypoint>& w);   // send a list (the answer arrives as mission().last_result)
    void download_mission();                             // ask for the drone's list (arrives as mission().items)
    void clear_mission();
    void start_mission(int first = 0);
    void request_params();                               // ask for the whole list; they arrive one at a time
'''),
 (r'''    const AckEntry& last_ack() const { return ack_; }
    const std::vector<ParamEntry>& params() const { return params_; }
''',
  r'''    const AckEntry& last_ack() const { return ack_; }
    const MissionLink& mission() const { return ms_; }
    const std::vector<ParamEntry>& params() const { return params_; }
'''),
 (r'''    void send_msg(const void* m);
    Transport& wire_;
''',
  r'''    void send_msg(const void* m);
    void send_up_count();  void send_up_item(int seq);  void send_download_request(int seq);
    Transport& wire_;
'''),
 (r'''    long bad_ = 0;
};
''',
  r'''    long bad_ = 0;
    MissionLink ms_;
    std::vector<Waypoint> up_;  int tx_next_ = 0, tries_ = 0, dl_count_ = 0;  uint64_t now_us_ = 0, last_tx_us_ = 0;
};
'''),
], done_mark='void upload_mission(const std::vector<Waypoint>& w);   // send a list (the answer arrives as mission().last_result)')

patch('link/mav_gcs.cpp', [
 (r'''}
void GcsLink::request_params() {
''',
  r'''}
// ---- missions ----
void GcsLink::send_up_count() {
    mavlink_message_t m;
    mavlink_msg_mission_count_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
                                        (uint16_t)up_.size(), MAV_MISSION_TYPE_MISSION, 0);
    send_msg(&m);  last_tx_us_ = now_us_;
}
void GcsLink::send_up_item(int seq) {
    if (seq < 0 || seq >= (int)up_.size()) return;
    const Waypoint& w = up_[seq];
    mavlink_message_t m;
    mavlink_msg_mission_item_int_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
        (uint16_t)seq, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, w.land ? MAV_CMD_NAV_LAND : MAV_CMD_NAV_WAYPOINT, 0, 1, w.hold_s, 0, 0, NAN,
        (int32_t)std::lround(w.lat_deg * 1e7), (int32_t)std::lround(w.lon_deg * 1e7), w.land ? 0.0f : w.height_m, MAV_MISSION_TYPE_MISSION);
    send_msg(&m);  last_tx_us_ = now_us_;
}
void GcsLink::send_download_request(int seq) {
    mavlink_message_t m;
    if (seq < 0) mavlink_msg_mission_request_list_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1, MAV_MISSION_TYPE_MISSION);
    else mavlink_msg_mission_request_int_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1, (uint16_t)seq, MAV_MISSION_TYPE_MISSION);
    send_msg(&m);  last_tx_us_ = now_us_;
}
void GcsLink::upload_mission(const std::vector<Waypoint>& w) {
    up_ = w;  tries_ = 0;  ms_.phase = MissionLink::Uploading;  ms_.last_result = -1;  tx_next_ = 0;
    send_up_count();
}
void GcsLink::download_mission() {
    tries_ = 0;  ms_.phase = MissionLink::Downloading;  ms_.items.clear();  tx_next_ = -1;  send_download_request(-1);
}
void GcsLink::clear_mission() {
    mavlink_message_t m;
    mavlink_msg_mission_clear_all_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1, MAV_MISSION_TYPE_MISSION);
    send_msg(&m);
}
void GcsLink::start_mission(int first) { command(MAV_CMD_MISSION_START, (float)first); }

void GcsLink::request_params() {
'''),
 (r'''void GcsLink::poll(uint64_t now_us) {
    uint8_t rx[512];
''',
  r'''void GcsLink::poll(uint64_t now_us) {
    now_us_ = now_us;
    if (ms_.phase != MissionLink::Idle && now_us - last_tx_us_ > 1000000) {          // no answer for a second: say it again
        if (++tries_ > 5) { ms_.phase = MissionLink::Idle;  ms_.last_result = -2;  ++ms_.result_serial;  log_.push_back("Mission: no answer from the drone"); }
        else if (ms_.phase == MissionLink::Uploading) { if (tx_next_ == 0) send_up_count();  else send_up_item(tx_next_ - 1); }
        else send_download_request(tx_next_);
    }
    uint8_t rx[512];
'''),
 (r'''                ack_.command = a.command;  ack_.result = a.result;  ++ack_.serial;  break; }
            case MAVLINK_MSG_ID_STATUSTEXT: {
''',
  r'''                ack_.command = a.command;  ack_.result = a.result;  ++ack_.serial;  break; }
            case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {                     // the drone wants item seq of ours
                mavlink_mission_request_int_t r;  mavlink_msg_mission_request_int_decode(&m, &r);
                if (ms_.phase == MissionLink::Uploading) { tx_next_ = r.seq + 1;  tries_ = 0;  send_up_item(r.seq); }
                break; }
            case MAVLINK_MSG_ID_MISSION_ACK: {
                mavlink_mission_ack_t a;  mavlink_msg_mission_ack_decode(&m, &a);
                if (ms_.phase == MissionLink::Downloading) ms_.items.clear();          // it refused to give us its list
                ms_.phase = MissionLink::Idle;  ms_.last_result = a.type;  ++ms_.result_serial;
                break; }
            case MAVLINK_MSG_ID_MISSION_COUNT: {                           // the answer to "what is your mission?"
                mavlink_mission_count_t c;  mavlink_msg_mission_count_decode(&m, &c);
                if (ms_.phase != MissionLink::Downloading) break;
                dl_count_ = c.count;  ms_.items.clear();  tries_ = 0;
                if (c.count == 0) { ms_.phase = MissionLink::Idle;  ++ms_.download_serial; }
                else { tx_next_ = 0;  send_download_request(0); }
                break; }
            case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
                mavlink_mission_item_int_t it;  mavlink_msg_mission_item_int_decode(&m, &it);
                if (ms_.phase != MissionLink::Downloading || it.seq != (int)ms_.items.size()) break;
                Waypoint w;  w.lat_deg = it.x * 1e-7;  w.lon_deg = it.y * 1e-7;  w.height_m = it.z;  w.hold_s = it.param1;  w.land = it.command == MAV_CMD_NAV_LAND;
                ms_.items.push_back(w);  tries_ = 0;
                if ((int)ms_.items.size() >= dl_count_) {
                    mavlink_message_t out;
                    mavlink_msg_mission_ack_pack_chan(MY_SYS, MY_COMP, CHAN, &out, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1, MAV_MISSION_ACCEPTED, MAV_MISSION_TYPE_MISSION, 0);
                    send_msg(&out);  ms_.phase = MissionLink::Idle;  ++ms_.download_serial;
                } else { tx_next_ = (int)ms_.items.size();  send_download_request(tx_next_); }
                break; }
            case MAVLINK_MSG_ID_MISSION_CURRENT: {
                mavlink_mission_current_t c;  mavlink_msg_mission_current_decode(&m, &c);
                ms_.current = c.seq;  ms_.total = c.total;  ms_.state = c.mission_state;  break; }
            case MAVLINK_MSG_ID_MISSION_ITEM_REACHED: {
                mavlink_mission_item_reached_t r;  mavlink_msg_mission_item_reached_decode(&m, &r);
                ms_.reached_seq = r.seq;  ++ms_.reached_serial;  break; }
            case MAVLINK_MSG_ID_STATUSTEXT: {
'''),
], done_mark='else mavlink_msg_mission_request_int_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1, (uint16_t)seq, MAV_MISSION_TYPE_MISSION);')

patch('gcs/gcs.cpp', [
 (r'''}
const char* command_words(int c) {
    switch (c) { case 400: return "arm / disarm";  case 22: return "take off";  case 21: return "land";  case 245: return "save numbers";  case 17: return "hold position";  case 192: return "fly to a spot"; }
    return "command";
}
''',
  r'''}
const char* command_words(int c) {
    switch (c) { case 400: return "arm / disarm";  case 22: return "take off";  case 21: return "land";  case 245: return "save numbers";  case 17: return "hold position";  case 192: return "fly to a spot";  case 300: return "start mission"; }
    return "command";
}
'''),
 (r'''    const Vec3 v = geo::to_local(lat, lon, o.alt_m, o);  north = v.x;  east = v.y;
}

struct History {                                  // the last minute, for the graphs and the map
''',
  r'''    const Vec3 v = geo::to_local(lat, lon, o.alt_m, o);  north = v.x;  east = v.y;
}

const char* mission_words(int r) {                 // MAV_MISSION_RESULT, in plain words
    switch (r) {
        case 0: return "stored on the drone";   case -2: return "no answer from the drone";   case 2: return "refused: frame";
        case 3: return "refused: item not supported";  case 4: return "refused: too many items";
        case 5: return "refused: a landing must be last";  case 6: return "refused: wait time";
        case 10: case 11: return "refused: place";  case 12: return "refused: height (0.5 to 100 m)";
        case 13: return "refused: out of order";  case 14: return "refused: a mission is running";  case 15: return "cancelled";
    }
    return "refused";
}

struct PlanPoint { float n = 0, e = 0, h = 6, hold = 0; };      // a planned waypoint, metres north / east of the drone's start

struct History {                                  // the last minute, for the graphs and the map
'''),
 (r'''    History hist;  double last_hist = 0, params_asked_at = -100;  bool was_ok = false;
    float takeoff_h = 5.0f;  bool force = false;  float goto_n = 20.0f, goto_e = 0.0f;
    std::vector<std::string> shown_log;

''',
  r'''    History hist;  double last_hist = 0, params_asked_at = -100;  bool was_ok = false;
    float takeoff_h = 5.0f;  bool force = false;  float goto_n = 20.0f, goto_e = 0.0f;
    std::vector<PlanPoint> plan;  bool land_end = false;  float plan_h = 6.0f;  long seen_download = 0;
    std::vector<std::string> shown_log;

'''),
 (r'''            double span = 15.0;
            span = std::max({span, std::fabs(dn) * 1.3, std::fabs(de) * 1.3, tgt ? std::fabs(tn) * 1.3 : 0.0, tgt ? std::fabs(te) * 1.3 : 0.0});
            const ImVec2 av = ImGui::GetContentRegionAvail();
            const double asp = av.x / std::max(1.0f, av.y - 40);
''',
  r'''            double span = 15.0;
            span = std::max({span, std::fabs(dn) * 1.3, std::fabs(de) * 1.3, tgt ? std::fabs(tn) * 1.3 : 0.0, tgt ? std::fabs(te) * 1.3 : 0.0});
            for (const PlanPoint& pp : plan) span = std::max({span, std::fabs((double)pp.n) * 1.3, std::fabs((double)pp.e) * 1.3});
            const ImVec2 av = ImGui::GetContentRegionAvail();
            const double asp = av.x / std::max(1.0f, av.y - 40);
'''),
 (r'''                if (tgt) ImPlot::PlotScatter("target", &te, &tn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Cross, ImPlotProp_MarkerSize, 12.0f));
                if (s.have_home) ImPlot::PlotScatter("drone", &de, &dn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Diamond, ImPlotProp_MarkerSize, 10.0f));
                if (ImPlot::IsPlotHovered() && ImGui::IsMouseDoubleClicked(0)) {       // a double click picks the spot to fly to
                    const ImPlotPoint m = ImPlot::GetPlotMousePos();
''',
  r'''                if (tgt) ImPlot::PlotScatter("target", &te, &tn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Cross, ImPlotProp_MarkerSize, 12.0f));
                if (s.have_home) ImPlot::PlotScatter("drone", &de, &dn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Diamond, ImPlotProp_MarkerSize, 10.0f));
                if (!plan.empty()) {                                                   // the planned mission: a line through numbered points
                    std::vector<double> px, py;  for (const PlanPoint& pp : plan) { px.push_back(pp.e);  py.push_back(pp.n); }
                    ImPlot::PlotLine("plan", px.data(), py.data(), (int)px.size());
                    ImPlot::PlotScatter("points", px.data(), py.data(), (int)px.size(), ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Circle, ImPlotProp_MarkerSize, 6.0f));
                    for (size_t i = 0; i < plan.size(); ++i) { char t[16];  std::snprintf(t, sizeof t, "%d", (int)i + 1);  ImPlot::PlotText(t, px[i], py[i], ImVec2(9, -9)); }
                }
                if (ImPlot::IsPlotHovered() && ImGui::IsMouseDoubleClicked(0)) {       // a double click picks the spot to fly to
                    const ImPlotPoint m = ImPlot::GetPlotMousePos();
'''),
 (r'''
        // ---------------- graphs ----------------
        ImGui::SetNextWindowPos(ImVec2(10, 580), once);  ImGui::SetNextWindowSize(ImVec2(1270, 310), once);
        ImGui::Begin("Graphs");
        {
''',
  r'''
        // ---------------- graphs ----------------
        ImGui::SetNextWindowPos(ImVec2(10, 580), once);  ImGui::SetNextWindowSize(ImVec2(900, 310), once);
        ImGui::Begin("Graphs");
        {
'''),
 (r'''                ImPlot::EndPlot();
            }
        }
        ImGui::End();
''',
  r'''                ImPlot::EndPlot();
            }
        }
        ImGui::End();

        // ---------------- mission: a list of places to fly to, one after the other ----------------
        ImGui::SetNextWindowPos(ImVec2(920, 580), once);  ImGui::SetNextWindowSize(ImVec2(360, 310), once);
        ImGui::Begin("Mission");
        {
            const MissionLink& ml = link.mission();
            if (ml.download_serial != seen_download) {                       // the drone's list has arrived: it becomes our plan
                seen_download = ml.download_serial;  plan.clear();  land_end = false;
                for (const Waypoint& w : ml.items) {
                    double n, e;  to_map(s, w.lat_deg, w.lon_deg, n, e);
                    if (w.land) { land_end = true;  continue; }
                    PlanPoint pp;  pp.n = (float)std::round(n * 10) / 10;  pp.e = (float)std::round(e * 10) / 10;  pp.h = w.height_m;  pp.hold = w.hold_s;  plan.push_back(pp);
                }
            }
            const bool running = ok && ((s.custom_mode >> 16) & 1);
            if (!ok) ImGui::TextDisabled("no drone");
            else if (running) ImGui::TextColored(ImVec4(0.24f, 0.86f, 0.59f, 1), "flying: item %d of %d", ml.current + 1, ml.total);
            else ImGui::Text("the drone holds %d item%s", ml.total, ml.total == 1 ? "" : "s");
            if (ml.phase == MissionLink::Uploading) { ImGui::SameLine();  ImGui::TextDisabled("sending..."); }
            else if (ml.phase == MissionLink::Downloading) { ImGui::SameLine();  ImGui::TextDisabled("fetching..."); }
            else if (ml.result_serial > 0) { ImGui::SameLine();  ImGui::TextDisabled("| %s", mission_words(ml.last_result)); }

            ImGui::BeginChild("##plan", ImVec2(0, 100), true);
            int del = -1;
            for (size_t i = 0; i < plan.size(); ++i) {
                ImGui::PushID((int)i);
                ImGui::Text("%zu", i + 1);  ImGui::SameLine(26);
                ImGui::SetNextItemWidth(52);  ImGui::InputFloat("##n", &plan[i].n, 0, 0, "%.0f");  ImGui::SameLine();
                ImGui::SetNextItemWidth(52);  ImGui::InputFloat("##e", &plan[i].e, 0, 0, "%.0f");  ImGui::SameLine();
                ImGui::SetNextItemWidth(44);  ImGui::InputFloat("##h", &plan[i].h, 0, 0, "%.0f");  ImGui::SameLine();
                ImGui::SetNextItemWidth(40);  ImGui::InputFloat("##w", &plan[i].hold, 0, 0, "%.0f");  ImGui::SameLine();
                if (ImGui::SmallButton("x")) del = (int)i;
                ImGui::PopID();
            }
            if (del >= 0) plan.erase(plan.begin() + del);
            if (plan.empty()) ImGui::TextDisabled("empty: pick a spot on the map, then Add");
            else ImGui::TextDisabled("north m, east m, height m, wait s");
            ImGui::EndChild();

            ImGui::SetNextItemWidth(60);  ImGui::InputFloat("height", &plan_h, 0, 0, "%.0f m");  ImGui::SameLine();
            if (ImGui::Button("Add the picked spot") && plan.size() < (size_t)MISSION_MAX) { PlanPoint pp;  pp.n = goto_n;  pp.e = goto_e;  pp.h = plan_h;  plan.push_back(pp); }
            ImGui::Checkbox("land at the last point", &land_end);  ImGui::SameLine();
            if (ImGui::SmallButton("clear plan")) plan.clear();
            ImGui::BeginDisabled(!ok);
            if (ImGui::Button("Send to drone", ImVec2(106, 28)) && s.have_home && !plan.empty()) {
                double npd, epd;  geo::metres_per_degree(s.home_lat_deg, npd, epd);
                std::vector<Waypoint> out;
                for (const PlanPoint& pp : plan) {
                    Waypoint w;  w.lat_deg = s.home_lat_deg + pp.n / npd;  w.lon_deg = s.home_lon_deg + pp.e / epd;  w.height_m = std::clamp(pp.h, 0.5f, 100.0f);  w.hold_s = std::max(0.0f, pp.hold);
                    out.push_back(w);
                }
                if (land_end) { Waypoint w = out.back();  w.land = true;  w.hold_s = 0;  out.push_back(w); }
                link.upload_mission(out);
            }
            ImGui::SameLine();  if (ImGui::Button("Get from drone", ImVec2(106, 28))) link.download_mission();
            ImGui::SameLine();  if (ImGui::Button("Clear drone", ImVec2(106, 28))) link.clear_mission();
            if (ImGui::Button("Start mission", ImVec2(160, 30))) link.start_mission();
            ImGui::SameLine();  if (ImGui::Button("Stop (hold)", ImVec2(160, 30))) link.hold_position();
            ImGui::EndDisabled();
        }
        ImGui::End();
'''),
], done_mark='switch (c) { case 400: return "arm / disarm";  case 22: return "take off";  case 21: return "land";  case 245: return "save numbers";  case 17: return "hold position";  case 192: return "fly to a spot";  case 300: return "start mission"; }')

patch('tests/test_mavlink.cpp', [
 (r'''    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
''',
  r'''    }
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
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
'''),
], done_mark='same = std::fabs(back[i].lat_deg - sq[i].lat_deg) < 2e-7 && std::fabs(back[i].lon_deg - sq[i].lon_deg) < 2e-7 && back[i].height_m == sq[i].height_m && back[i].hold_s == sq[i].hold_s && !back[i].land;')
