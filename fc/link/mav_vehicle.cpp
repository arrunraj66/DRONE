#include "mav_vehicle.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include "mavlink.h"            // third_party/mavlink/common/mavlink.h (MIT licence)
#include "geo.h"
#include "param_table.h"
#include "mission_wire.h"

namespace {
const mavlink_channel_t CHAN = MAVLINK_COMM_0;
const uint8_t COMP = MAV_COMP_ID_AUTOPILOT1;
const uint64_t HB_US = 1000000, SYS_US = 500000, ATT_US = 100000, POS_US = 200000;       // 1, 2, 10, 5 per second
const uint64_t HOME_US = 5000000, TGT_US = 500000;                                       // 0.2 and 2 per second

// Heartbeat "custom mode": the height mode in the low byte, the position mode (0 off, 1 hold, 2 going) in the next,
// and bit 16 = a mission is being flown.
uint32_t custom_mode(const Flight& f) { return (uint32_t)f.mode() | ((uint32_t)f.pos_mode() << 8) | ((uint32_t)f.mission_running() << 16); }

const char* mode_name(Flight::Mode m) {
    switch (m) { case Flight::Mode::Stick: return "stick";   case Flight::Mode::Hold: return "hold height";
                 case Flight::Mode::TakingOff: return "taking off";  case Flight::Mode::Landing: return "landing";
                 case Flight::Mode::Landed: return "landed"; }
    return "?";
}
}  // namespace

MavVehicle::MavVehicle(Transport& wire, int sysid, std::string params_path)
    : wire_(wire), sysid_(sysid), params_path_(std::move(params_path)) {}

void MavVehicle::say(int severity, const std::string& text) { texts_.push_back({severity, text}); }

void MavVehicle::send_msg(const void* mm) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    wire_.send(buf, mavlink_msg_to_send_buffer(buf, (const mavlink_message_t*)mm));  ++sent_;
}
std::string MavVehicle::prearm_reason(const Flight& f) const {
    const Flight::ArmCheck c = f.check_arm();
    if (c != Flight::ArmCheck::Ok) return Flight::arm_check_text(c);
    if (f.params().arm_check > 0.5 && last_x_.remaining_pct >= 0 && last_x_.remaining_pct < 20) return "battery low (under 20 %)";
    return "";
}
void MavVehicle::request_item(int seq) {
    mavlink_message_t m;
    mavlink_msg_mission_request_int_pack_chan((uint8_t)sysid_, COMP, CHAN, &m, (uint8_t)up_sys_, (uint8_t)up_comp_, (uint16_t)seq, (uint8_t)up_type_);
    send_msg(&m);  up_last_us_ = now_us_;
}

void MavVehicle::service(Flight& flight, Hal& hal, const LinkExtras& x) {
    const uint64_t now = hal.now_us();
    now_us_ = now;  last_x_ = x;
    auto out = [&](const mavlink_message_t& m) {
        uint8_t buf[MAVLINK_MAX_PACKET_LEN];
        const uint16_t n = mavlink_msg_to_send_buffer(buf, &m);
        wire_.send(buf, n);  ++sent_;
    };
    const uint8_t sys = (uint8_t)sysid_;
    mavlink_message_t m;

    // ---- 1) what arrived ----
    uint8_t rx[512];
    for (size_t n; (n = wire_.recv(rx, sizeof rx)) > 0;) {
        for (size_t i = 0; i < n; ++i) {
            mavlink_status_t st;
            const uint8_t r = mavlink_parse_char(CHAN, rx[i], &m, &st);
            if (r == MAVLINK_FRAMING_OK) { ++received_;  handle(flight, &m); }
            else if (r == MAVLINK_FRAMING_BAD_CRC) ++bad_;
        }
    }

    // ---- the flight code is told what only the link knows: the battery, and how long the ground station has been silent ----
    flight.report_battery_pct(x.remaining_pct);
    flight.report_link_age_s(rx_seen_ ? (double)(now - last_rx_us_) * 1e-6 : -1.0);

    // ---- 2) a change of state is worth a sentence ----
    if (flight.release_serial() != prev_release_) { prev_release_ = flight.release_serial();  say(MAV_SEVERITY_NOTICE, "Load released"); }
    const bool armed = flight.armed();  const int mode = (int)flight.mode();
    if (have_prev_ && armed != prev_armed_) say(MAV_SEVERITY_INFO, armed ? "Armed" : "Disarmed");
    if (have_prev_ && mode != prev_mode_) {
        const Flight::Mode fm = flight.mode();
        if (fm == Flight::Mode::Landed) say(MAV_SEVERITY_NOTICE, "Landed");          // landing disarms in the same tick
        else if (armed) say(MAV_SEVERITY_INFO, std::string("Mode: ") + mode_name(fm));
    }
    const int pmode = (int)flight.pos_mode();
    if (have_prev_ && pmode != prev_pmode_) {
        static const char* P[] = {"Position: free", "Position: holding", "Position: going"};
        say(MAV_SEVERITY_INFO, P[pmode]);
    }
    prev_pmode_ = pmode;
    const bool gps_ok = flight.gps_ok();
    if (gps_ok != prev_gps_ok_ && (gps_ok || had_gps_)) say(gps_ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING, gps_ok ? "GPS: ok" : "GPS: lost");
    if (gps_ok) had_gps_ = true;
    prev_gps_ok_ = gps_ok;
    // before arming: say what is missing, and when it all becomes fine (only while on the ground)
    if (!armed) {
        const std::string why = prearm_reason(flight);
        if (why != prev_prearm_) { prev_prearm_ = why;  say(why.empty() ? MAV_SEVERITY_INFO : MAV_SEVERITY_NOTICE, why.empty() ? "Ready to arm" : "Not ready: " + why); }
    } else prev_prearm_ = "?";
    if (flight.failsafe_serial() != prev_failsafe_) { prev_failsafe_ = flight.failsafe_serial();  say(MAV_SEVERITY_CRITICAL, std::string("Failsafe: ") + flight.failsafe_text()); }
    {   const bool low = armed && x.remaining_pct >= 0 && x.remaining_pct < flight.params().batt_low_pct;
        if (low && !prev_batt_low_) say(MAV_SEVERITY_WARNING, "Battery low: " + std::to_string((int)x.remaining_pct) + " %");
        prev_batt_low_ = low;
    }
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
            mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, (uint8_t)up_sys_, (uint8_t)up_comp_, MAV_MISSION_OPERATION_CANCELLED, (uint8_t)up_type_, 0);  out(m);
        } else request_item(up_next_);                                    // ask again: the answer may have been lost
    }
    have_prev_ = true;  prev_armed_ = armed;  prev_mode_ = mode;
    while (!texts_.empty()) {
        char txt[51] = {0};  std::strncpy(txt, texts_.front().text.c_str(), 50);
        mavlink_msg_statustext_pack_chan(sys, COMP, CHAN, &m, (uint8_t)texts_.front().severity, txt, 0, 0);
        out(m);  texts_.pop_front();
    }

    // ---- 3) what is due ----
    const uint32_t ms = (uint32_t)(now / 1000);
    if (now >= next_hb_) {
        next_hb_ = now + HB_US;
        const uint8_t base = (uint8_t)(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (armed ? (uint8_t)MAV_MODE_FLAG_SAFETY_ARMED : 0));
        mavlink_msg_heartbeat_pack_chan(sys, COMP, CHAN, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, base,
                                        custom_mode(flight), armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
        out(m);
    }
    const Quat q = flight.estimator().attitude();
    const Euler e = to_euler(q);
    if (now >= next_att_) {
        next_att_ = now + ATT_US;
        const Vec3 g = hal.read_imu().gyro;
        mavlink_msg_attitude_pack_chan(sys, COMP, CHAN, &m, ms, (float)e.roll, (float)e.pitch, (float)e.yaw,
                                       (float)g.x, (float)g.y, (float)g.z);
        out(m);
    }
    if (now >= next_pos_) {
        next_pos_ = now + POS_US;
        // the height is what the DRONE believes (barometer + accelerometer), the same number it flies by
        double hdg = e.yaw * 180.0 / M_PI;  if (hdg < 0) hdg += 360.0;
        // Where it believes it is. With a GPS that is its own navigation (the first fix is the map origin); without one,
        // whatever the owner says (the simulator's truth, or nothing).
        double lat = x.lat_deg, lon = x.lon_deg, alt = x.alt_msl_m, vn = x.vel_ned.x, ve = x.vel_ned.y;
        if (flight.nav().ready()) {
            geo::from_local(Vec3{flight.nav().north_m(), flight.nav().east_m(), -flight.height_m()}, flight.nav().origin(), lat, lon, alt);
            vn = flight.nav().vel_n();  ve = flight.nav().vel_e();
        }
        mavlink_msg_global_position_int_pack_chan(sys, COMP, CHAN, &m, ms,
            (int32_t)std::lround(lat * 1e7), (int32_t)std::lround(lon * 1e7), (int32_t)std::lround(alt * 1000),
            (int32_t)std::lround(flight.height_m() * 1000),
            (int16_t)std::lround(vn * 100), (int16_t)std::lround(ve * 100), (int16_t)std::lround(-flight.climb_mps() * 100),
            (uint16_t)std::lround(hdg * 100));
        out(m);
    }
    if (now >= next_sens_) {                                         // raw sensor readings, 5 per second (the SETUP page shows them)
        next_sens_ = now + 200000;
        const ImuSample im = hal.read_imu();  const BaroSample bs = hal.read_baro();  const MagSample mg = hal.read_mag();  const GpsSample gp = hal.read_gps();
        auto mg_of = [](double ms2) { return (int16_t)std::lround(ms2 / 9.80665 * 1000.0); };              // m/s^2 to milli-g
        auto mr_of = [](double rad) { return (int16_t)std::lround(rad * 1000.0); };                         // rad/s to milli-rad/s
        auto mt_of = [](double ut) { return (int16_t)std::lround(ut * 10.0); };                             // microtesla to milli-gauss
        mavlink_msg_scaled_imu_pack_chan(sys, COMP, CHAN, &m, ms, mg_of(im.accel.x), mg_of(im.accel.y), mg_of(im.accel.z),
                                         mr_of(im.gyro.x), mr_of(im.gyro.y), mr_of(im.gyro.z), mt_of(mg.field_ut.x), mt_of(mg.field_ut.y), mt_of(mg.field_ut.z), 0);
        out(m);
        if (bs.valid) { mavlink_msg_scaled_pressure_pack_chan(sys, COMP, CHAN, &m, ms, (float)(bs.pressure_pa / 100.0), 0.0f, 0, 0);  out(m); }
        mavlink_msg_gps_raw_int_pack_chan(sys, COMP, CHAN, &m, (uint64_t)now, (uint8_t)(gp.valid ? gp.fix_type : 0), (int32_t)std::lround(gp.lat_deg * 1e7), (int32_t)std::lround(gp.lon_deg * 1e7),
                                          (int32_t)std::lround(gp.alt_m * 1000), UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX, (uint8_t)gp.satellites, 0, 0, 0, 0, 0, 0);
        out(m);
    }
    if (flight.nav().ready() && now >= next_home_) {                  // where (0, 0) of the map is on earth
        next_home_ = now + HOME_US;
        const geo::Origin& o = flight.nav().origin();
        const float q[4] = {1, 0, 0, 0};
        mavlink_msg_home_position_pack_chan(sys, COMP, CHAN, &m, (int32_t)std::lround(o.lat_deg * 1e7), (int32_t)std::lround(o.lon_deg * 1e7),
                                            (int32_t)std::lround(o.alt_m * 1000), 0, 0, 0, q, 0, 0, 0, now);
        out(m);
    }
    if (flight.pos_mode() != Flight::PosMode::Off && flight.nav().ready() && now >= next_tgt_) {      // where it is trying to go
        next_tgt_ = now + TGT_US;
        double tlat, tlon, talt;
        geo::from_local(Vec3{flight.target_north(), flight.target_east(), -flight.height_target()}, flight.nav().origin(), tlat, tlon, talt);
        mavlink_msg_position_target_global_int_pack_chan(sys, COMP, CHAN, &m, ms, MAV_FRAME_GLOBAL_INT, 0x0FF8,
            (int32_t)std::lround(tlat * 1e7), (int32_t)std::lround(tlon * 1e7), (float)talt, 0, 0, 0, 0, 0, 0, 0, 0);
        out(m);
    }
    if (now >= next_cur_) {                                            // which item is being flown
        next_cur_ = now + 1000000;
        const int total = (int)flight.mission().size();
        const uint8_t state = total == 0 ? MISSION_STATE_NO_MISSION : flight.mission_running() ? MISSION_STATE_ACTIVE
                            : flight.mission_completed() ? MISSION_STATE_COMPLETE : MISSION_STATE_NOT_STARTED;
        mavlink_msg_mission_current_pack_chan(sys, COMP, CHAN, &m, (uint16_t)(flight.mission_running() ? flight.mission_index() : 0), (uint16_t)total, state, 0, 0, 0, 0);
        out(m);
    }
    if (now >= next_sys_) {
        next_sys_ = now + SYS_US;
        const uint32_t sensors = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE | MAV_SYS_STATUS_SENSOR_GPS | MAV_SYS_STATUS_PREARM_CHECK;
        const bool baro_ok = flight.height_estimator().ready();
        const uint32_t health = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | (baro_ok ? (uint32_t)MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE : 0u) | (flight.gps_ok() ? (uint32_t)MAV_SYS_STATUS_SENSOR_GPS : 0u) | (prearm_reason(flight).empty() ? (uint32_t)MAV_SYS_STATUS_PREARM_CHECK : 0u);
        mavlink_msg_sys_status_pack_chan(sys, COMP, CHAN, &m, sensors, sensors, health, 0,
            x.volts > 0 ? (uint16_t)std::lround(x.volts * 1000) : UINT16_MAX,
            x.volts > 0 ? (int16_t)std::lround(x.amps * 100) : (int16_t)-1,
            x.remaining_pct >= 0 ? (int8_t)std::lround(x.remaining_pct) : (int8_t)-1,
            0, 0, 0, 0, 0, 0, 0, 0, 0);
        out(m);
    }
    // the parameter list goes out one per call, so a long list never holds up the control loop
    if (param_next_ >= 0) {
        int n;  const ParamDef* t = param_table(n);
        if (param_next_ >= n) param_next_ = -1;
        else {
            Params p = flight.params();
            mavlink_msg_param_value_pack_chan(sys, COMP, CHAN, &m, t[param_next_].name, (float)*t[param_next_].ref(p),
                                              MAV_PARAM_TYPE_REAL32, (uint16_t)n, (uint16_t)param_next_);
            out(m);  ++param_next_;
        }
    }
}

void MavVehicle::handle(Flight& flight, const void* vmsg) {
    const mavlink_message_t& in = *(const mavlink_message_t*)vmsg;
    const uint8_t sys = (uint8_t)sysid_;
    mavlink_message_t m;
    last_rx_us_ = now_us_;  rx_seen_ = true;                // anything from the ground station counts as "still there"
    auto out = [&](const mavlink_message_t& mm) {
        uint8_t buf[MAVLINK_MAX_PACKET_LEN];
        wire_.send(buf, mavlink_msg_to_send_buffer(buf, &mm));  ++sent_;
    };
    auto mine = [&](int target_sys, int target_comp) {
        return (target_sys == 0 || target_sys == sysid_) && (target_comp == 0 || target_comp == COMP);
    };
    auto param_reply = [&](int i, Params& p) {
        int n;  const ParamDef* t = param_table(n);
        mavlink_msg_param_value_pack_chan(sys, COMP, CHAN, &m, t[i].name, (float)*t[i].ref(p), MAV_PARAM_TYPE_REAL32, (uint16_t)n, (uint16_t)i);
        out(m);
    };

    switch (in.msgid) {
    case MAVLINK_MSG_ID_COMMAND_LONG: {
        mavlink_command_long_t c;  mavlink_msg_command_long_decode(&in, &c);
        if (!mine(c.target_system, c.target_component)) return;               // someone else's drone
        uint8_t result = MAV_RESULT_UNSUPPORTED;
        const bool ready = flight.height_estimator().ready();
        if (c.command == MAV_CMD_COMPONENT_ARM_DISARM) {
            if (c.param1 > 0.5f) {
                if (flight.armed()) result = MAV_RESULT_ACCEPTED;
                else if (!prearm_reason(flight).empty()) { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "PreArm: " + prearm_reason(flight)); }
                else { flight.arm();  result = MAV_RESULT_ACCEPTED; }
            } else {
                const bool force = std::lround(c.param2) == 21196;           // the same magic number every MAVLink autopilot uses
                if (!flight.armed()) result = MAV_RESULT_ACCEPTED;
                else if (flight.height_m() > 0.5 && !force) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Disarm refused: in the air"); }
                else { flight.disarm();  result = MAV_RESULT_ACCEPTED; }
            }
        } else if (c.command == MAV_CMD_NAV_TAKEOFF) {
            if (!flight.armed()) { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Takeoff refused: not armed"); }
            else if (!ready)     { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Takeoff refused: barometer not ready"); }
            else if (!(c.param7 >= 0.5f && c.param7 <= 100.0f)) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Takeoff refused: height must be 0.5 to 100 m"); }
            else if (flight.params().fence_alt > 0 && c.param7 > flight.params().fence_alt) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Takeoff refused: above the fence height"); }
            else { flight.takeoff_to(c.param7);  result = MAV_RESULT_ACCEPTED; }
        } else if (c.command == MAV_CMD_NAV_LAND) {
            if (!flight.armed()) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Land refused: not armed"); }
            else { flight.land();  result = MAV_RESULT_ACCEPTED; }
        } else if (c.command == MAV_CMD_NAV_LOITER_UNLIM) {                   // "stay where you are"
            if (!flight.armed()) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Hold refused: not armed"); }
            else if (flight.hold_position()) result = MAV_RESULT_ACCEPTED;
            else { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Hold refused: no GPS position yet"); }
        } else if (c.command == MAV_CMD_MISSION_START) {                      // fly the uploaded list
            const int first = (std::isfinite(c.param1) && c.param1 >= 0) ? (int)std::lround(c.param1) : 0;
            switch (flight.start_mission(first)) {
            case Flight::MissionStart::Ok:        result = MAV_RESULT_ACCEPTED;  break;
            case Flight::MissionStart::NotArmed:  result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: not armed");  break;
            case Flight::MissionStart::NoGps:     result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Mission refused: no GPS position yet");  break;
            case Flight::MissionStart::Empty:     result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: nothing to fly");  break;
            case Flight::MissionStart::NotFlying: result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Mission refused: take off first");  break;
            case Flight::MissionStart::BadCompass: result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Mission refused: compass not trusted");  break;
            case Flight::MissionStart::OutsideFence: result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: a point is outside the fence");  break;
            case Flight::MissionStart::TooFar:    result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Mission refused: a point is over 2 km away");  break;
            }
        } else if (c.command == MAV_CMD_NAV_RETURN_TO_LAUNCH) {
            if (!flight.armed()) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Return refused: not armed"); }
            else if (flight.return_home()) result = MAV_RESULT_ACCEPTED;
            else { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Return refused: no clear way home"); }
        } else if (c.command == MAV_CMD_DO_GRIPPER) {
            if (c.param2 == 0.0f) { flight.release();  result = MAV_RESULT_ACCEPTED; }
            else result = MAV_RESULT_DENIED;
        } else if (c.command == MAV_CMD_USER_1) {                             // SIMULATOR ONLY: hold the drone for calibration
            if (!sim_pose) result = MAV_RESULT_UNSUPPORTED;
            else if (flight.armed()) result = MAV_RESULT_DENIED;
            else { sim_pose(sim_pose_who, (int)std::lround(c.param1), c.param2, c.param7);  result = MAV_RESULT_ACCEPTED; }
        } else if (c.command == MAV_CMD_PREFLIGHT_STORAGE) {
            if (c.param1 > 0.5f) {                                            // 1 = write the parameters to storage
                if (!params_path_.empty() && params_save(flight.params(), params_path_)) { result = MAV_RESULT_ACCEPTED;  say(MAV_SEVERITY_INFO, "Parameters saved"); }
                else { result = MAV_RESULT_FAILED;  say(MAV_SEVERITY_WARNING, "Parameters NOT saved"); }
            } else result = MAV_RESULT_ACCEPTED;
        }
        mavlink_msg_command_ack_pack_chan(sys, COMP, CHAN, &m, c.command, result, 0, 0, in.sysid, in.compid);
        out(m);
        break; }
    case MAVLINK_MSG_ID_COMMAND_INT: {                      // "fly to this latitude and longitude" arrives this way
        mavlink_command_int_t c;  mavlink_msg_command_int_decode(&in, &c);
        if (!mine(c.target_system, c.target_component)) return;
        uint8_t result = MAV_RESULT_UNSUPPORTED;
        if (c.command == MAV_CMD_DO_SET_HOME) {
            const double lat = c.x * 1e-7, lon = c.y * 1e-7;
            double n = 0, e = 0;
            if (!flight.nav().ready() || !(std::fabs(lat) <= 90 && std::fabs(lon) <= 180)) result = MAV_RESULT_TEMPORARILY_REJECTED;
            else {
                flight.nav().to_local(lat, lon, n, e);
                if (std::hypot(n, e) > 2000) result = MAV_RESULT_DENIED;
                else { flight.set_home(n, e);  result = MAV_RESULT_ACCEPTED;  say(MAV_SEVERITY_INFO, "Home moved"); }
            }
        } else if (c.command == MAV_CMD_DO_REPOSITION) {
            const double lat = c.x * 1e-7, lon = c.y * 1e-7;
            double n = 0, e = 0;
            if (!flight.armed()) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: not armed"); }
            else if (!flight.nav().ready()) { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Go-to refused: no GPS position yet"); }
            else if (!(std::fabs(lat) <= 90 && std::fabs(lon) <= 180)) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: bad position"); }
            else {
                flight.nav().to_local(lat, lon, n, e);
                if (std::hypot(n, e) > 2000) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: over 2 km from home"); }
                else if (flight.params().fence_radius > 0 && std::hypot(n, e) > flight.params().fence_radius) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: outside the fence"); }
                else if (!flight.path_clear(n, e)) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: a no-go fence is in the way"); }
                else if (flight.go_to(n, e)) {
                    result = MAV_RESULT_ACCEPTED;
                    if (c.z >= 0.5f && c.z <= 100.0f && flight.mode() == Flight::Mode::Hold) flight.hold_height(c.z);   // NaN fails both tests: keep the height
                } else result = MAV_RESULT_TEMPORARILY_REJECTED;
            }
        }
        mavlink_msg_command_ack_pack_chan(sys, COMP, CHAN, &m, c.command, result, 0, 0, in.sysid, in.compid);
        out(m);
        break; }
    case MAVLINK_MSG_ID_MISSION_COUNT: {                    // upload starts: "I will send you N items"
        mavlink_mission_count_t c;  mavlink_msg_mission_count_decode(&in, &c);
        if (!mine(c.target_system, c.target_component)) return;
        auto ack = [&](int type) { mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, (uint8_t)type, c.mission_type, 0);  out(m); };
        if (c.mission_type != MAV_MISSION_TYPE_MISSION && c.mission_type != MAV_MISSION_TYPE_FENCE && c.mission_type != MAV_MISSION_TYPE_RALLY) { ack(MAV_MISSION_UNSUPPORTED);  break; }
        if (flight.mission_running()) { ack(MAV_MISSION_DENIED);  say(MAV_SEVERITY_WARNING, "Upload refused: a mission is running"); break; }
        const int room = c.mission_type == MAV_MISSION_TYPE_MISSION ? MISSION_MAX : c.mission_type == MAV_MISSION_TYPE_FENCE ? FENCE_PTS_MAX : RALLY_MAX;
        if (c.count > room) { ack(MAV_MISSION_NO_SPACE);  say(MAV_SEVERITY_WARNING, "Upload refused: too many items");  break; }
        up_type_ = c.mission_type;  up_fence_ = GeoFence{};  up_rally_ = RallyList{};  corners_left_ = 0;
        if (c.count == 0) {
            if (up_type_ == MAV_MISSION_TYPE_MISSION) flight.set_mission({});
            else if (up_type_ == MAV_MISSION_TYPE_FENCE) flight.set_fence(up_fence_);
            else flight.set_rally(up_rally_);
            ack(MAV_MISSION_ACCEPTED);  break;
        }
        up_.clear();  up_count_ = c.count;  up_next_ = 0;  up_tries_ = 0;  up_active_ = true;  up_sys_ = in.sysid;  up_comp_ = in.compid;
        request_item(0);
        break; }
    case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
        mavlink_mission_item_int_t it;  mavlink_msg_mission_item_int_decode(&in, &it);
        if (!mine(it.target_system, it.target_component) || !up_active_ || it.mission_type != up_type_) return;
        if (it.seq != up_next_) { request_item(up_next_);  break; }       // a repeat or a gap: ask for the one we want
        auto done = [&](int type) { up_active_ = false;  mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, (uint8_t)type, (uint8_t)up_type_, 0);  out(m); };
        auto bad = [&](int type) { done(type);  say(MAV_SEVERITY_WARNING, "Upload refused: item " + std::to_string(it.seq)); };
        const double lat = it.x * 1e-7, lon = it.y * 1e-7;
        const bool place = std::fabs(lat) <= 90 && std::fabs(lon) <= 180 && (it.x != 0 || it.y != 0);
        if (up_type_ == MAV_MISSION_TYPE_FENCE) {           // corners of polygons; param1 says how many this polygon has
            const bool in_c = it.command == MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, out_c = it.command == MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION;
            if (!in_c && !out_c) { bad(MAV_MISSION_UNSUPPORTED);  break; }
            if (!place) { bad(MAV_MISSION_INVALID_PARAM5_X);  break; }
            if (corners_left_ == 0) {
                if (up_fence_.nzones >= FENCE_ZONES_MAX || !(it.param1 >= 3 && it.param1 <= FENCE_PTS_MAX)) { bad(MAV_MISSION_INVALID_PARAM1);  break; }
                up_fence_.zone[up_fence_.nzones++] = FenceZone{out_c, up_fence_.npts, (int)it.param1};  corners_left_ = (int)it.param1;
            } else if (up_fence_.zone[up_fence_.nzones - 1].keep_out != out_c) { bad(MAV_MISSION_INVALID);  break; }
            up_fence_.lat[up_fence_.npts] = lat;  up_fence_.lon[up_fence_.npts] = lon;  ++up_fence_.npts;  --corners_left_;
        } else if (up_type_ == MAV_MISSION_TYPE_RALLY) {
            if (it.command != MAV_CMD_NAV_RALLY_POINT) { bad(MAV_MISSION_UNSUPPORTED);  break; }
            if (!place) { bad(MAV_MISSION_INVALID_PARAM5_X);  break; }
            up_rally_.lat[up_rally_.n] = lat;  up_rally_.lon[up_rally_.n] = lon;  ++up_rally_.n;
        } else {
            Waypoint w;
            const int why = wire::from_item({it.command, it.param1, it.param2}, w);
            if (why) { bad(why < 0 ? MAV_MISSION_UNSUPPORTED : why == 1 ? MAV_MISSION_INVALID_PARAM1 : MAV_MISSION_INVALID_PARAM2);  break; }
            if (w.cmd == DoCmd::Jump && (int)w.arg >= it.seq) { bad(MAV_MISSION_INVALID_PARAM1);  break; }          // only backwards
            if (w.cmd == DoCmd::None) {
                if (it.frame != MAV_FRAME_GLOBAL_RELATIVE_ALT && it.frame != MAV_FRAME_GLOBAL_RELATIVE_ALT_INT) { bad(MAV_MISSION_UNSUPPORTED_FRAME);  break; }
                if (w.land) {
                    if (it.seq != up_count_ - 1) { bad(MAV_MISSION_INVALID);  break; }                   // landing ends the flight: it must come last
                    if (!(std::fabs(lat) <= 90 && std::fabs(lon) <= 180)) { bad(MAV_MISSION_INVALID_PARAM5_X);  break; }
                } else {
                    if (!place) { bad(MAV_MISSION_INVALID_PARAM5_X);  break; }
                    if (!(it.z >= 0.5f && it.z <= 100.0f)) { bad(MAV_MISSION_INVALID_PARAM7);  break; }
                    w.height_m = it.z;
                }
                w.lat_deg = lat;  w.lon_deg = lon;                                   // a landing at 0 and 0: land right here
            }
            up_.push_back(w);
        }
        ++up_next_;  up_tries_ = 0;
        if (up_next_ < up_count_) { request_item(up_next_);  break; }
        if (up_type_ == MAV_MISSION_TYPE_FENCE) {
            if (corners_left_ != 0 || !flight.set_fence(up_fence_)) { done(MAV_MISSION_INVALID);  break; }
            done(MAV_MISSION_ACCEPTED);  say(MAV_SEVERITY_INFO, "Fence stored: " + std::to_string(up_fence_.nzones) + " shapes");
        } else if (up_type_ == MAV_MISSION_TYPE_RALLY) {
            flight.set_rally(up_rally_);  done(MAV_MISSION_ACCEPTED);  say(MAV_SEVERITY_INFO, "Rally points stored: " + std::to_string(up_rally_.n));
        } else {
            flight.set_mission(up_);  done(MAV_MISSION_ACCEPTED);  say(MAV_SEVERITY_INFO, "Mission stored: " + std::to_string(up_.size()) + " items");
        }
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
        const MissionList& list = flight.mission();
        if (r.mission_type != MAV_MISSION_TYPE_MISSION || r.seq >= list.size()) {
            mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, MAV_MISSION_INVALID_SEQUENCE, r.mission_type, 0);  out(m);
            break;
        }
        const Waypoint& w = list[r.seq];
        const bool cur = flight.mission_running() && flight.mission_index() == (int)r.seq;
        const wire::Item wi = wire::to_item(w);
        mavlink_msg_mission_item_int_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, r.seq,
            w.cmd == DoCmd::None ? MAV_FRAME_GLOBAL_RELATIVE_ALT_INT : MAV_FRAME_MISSION,
            (uint16_t)wi.cmd, cur ? 1 : 0, 1, wi.p1, wi.p2, 0, NAN,
            (int32_t)std::lround(w.lat_deg * 1e7), (int32_t)std::lround(w.lon_deg * 1e7), (w.land || w.cmd != DoCmd::None) ? 0.0f : w.height_m, MAV_MISSION_TYPE_MISSION);
        out(m);
        break; }
    case MAVLINK_MSG_ID_MISSION_CLEAR_ALL: {
        mavlink_mission_clear_all_t c;  mavlink_msg_mission_clear_all_decode(&in, &c);
        if (!mine(c.target_system, c.target_component)) return;
        int type = MAV_MISSION_ACCEPTED;
        const bool all = c.mission_type == MAV_MISSION_TYPE_ALL;
        if (flight.mission_running()) { type = MAV_MISSION_DENIED;  say(MAV_SEVERITY_WARNING, "Clear refused: a mission is running"); }
        else {
            if (all || c.mission_type == MAV_MISSION_TYPE_MISSION) flight.set_mission({});
            if (all || c.mission_type == MAV_MISSION_TYPE_FENCE) flight.set_fence(GeoFence{});
            if (all || c.mission_type == MAV_MISSION_TYPE_RALLY) flight.set_rally(RallyList{});
            up_active_ = false;
        }
        mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, (uint8_t)type, c.mission_type, 0);  out(m);
        break; }
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST: {
        mavlink_param_request_list_t r;  mavlink_msg_param_request_list_decode(&in, &r);
        if (mine(r.target_system, r.target_component)) param_next_ = 0;
        break; }
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ: {
        mavlink_param_request_read_t r;  mavlink_msg_param_request_read_decode(&in, &r);
        if (!mine(r.target_system, r.target_component)) return;
        char name[17] = {0};  std::memcpy(name, r.param_id, 16);
        int n;  param_table(n);
        const int i = r.param_index >= 0 ? r.param_index : param_find(name);
        Params p = flight.params();
        if (i >= 0 && i < n) param_reply(i, p);
        break; }
    case MAVLINK_MSG_ID_PARAM_SET: {
        mavlink_param_set_t s;  mavlink_msg_param_set_decode(&in, &s);
        if (!mine(s.target_system, s.target_component)) return;
        char name[17] = {0};  std::memcpy(name, s.param_id, 16);
        const int i = param_find(name);
        if (i < 0) return;                                                     // not one of ours: say nothing
        int n;  const ParamDef* t = param_table(n);
        Params p = flight.params();
        const double v = param_round(s.param_value);
        if (std::isfinite(v) && v >= t[i].lo && v <= t[i].hi) { *t[i].ref(p) = v;  flight.set_params(p); }
        else say(MAV_SEVERITY_WARNING, std::string(t[i].name) + " refused: out of range");
        param_reply(i, p = flight.params());                                   // the answer is always the value now in force
        break; }
    default: break;
    }
}
