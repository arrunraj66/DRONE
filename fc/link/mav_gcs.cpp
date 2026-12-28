#include "mav_gcs.h"
#include <cstring>
#include <cmath>
#include "mavlink.h"
#include "mission_wire.h"

namespace {
const mavlink_channel_t CHAN = MAVLINK_COMM_1;            // a second parser, so a test can hold both ends in one program
const uint8_t MY_SYS = 255, MY_COMP = MAV_COMP_ID_MISSIONPLANNER;   // 255 is the convention for a ground station
}

const char* GcsLink::mode_name(uint32_t m) {
    static const char* N[] = {"stick", "hold height", "taking off", "landing", "landed"};
    m &= 0xFF;
    return m < 5 ? N[m] : "?";
}
const char* GcsLink::pos_name(uint32_t m) {
    static const char* N[] = {"free", "holding position", "going to a spot"};
    m = (m >> 8) & 0xFF;
    return m < 3 ? N[m] : "?";
}

void GcsLink::send_msg(const void* mm) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    wire_.send(buf, mavlink_msg_to_send_buffer(buf, (const mavlink_message_t*)mm));
}

void GcsLink::request_sensor_streams() {
    const uint8_t tsys = (uint8_t)(st_.sysid ? st_.sysid : 1);
    mavlink_message_t m;
    static const int ids[] = {1, 24, 26, 27, 29, 33, 65, 74, 116, 129, 137, 143, 241};            // SYS_STATUS, GPS_RAW_INT, SCALED_IMU, RAW_IMU, SCALED_PRESSURE, GLOBAL_POSITION_INT, RC_CHANNELS, VFR_HUD, SCALED_IMU2, SCALED_IMU3, SCALED_PRESSURE2, SCALED_PRESSURE3, VIBRATION
    for (int id : ids) {
        mavlink_msg_command_long_pack_chan(MY_SYS, MY_COMP, CHAN, &m, tsys, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_SET_MESSAGE_INTERVAL, 0, (float)id, 200000.f, 0, 0, 0, 0, 0);
        send_msg(&m);
    }
    mavlink_msg_request_data_stream_pack_chan(MY_SYS, MY_COMP, CHAN, &m, tsys, MAV_COMP_ID_AUTOPILOT1, MAV_DATA_STREAM_ALL, 5, 1);     // older firmware
    send_msg(&m);
}

void GcsLink::command(int cmd, float p1, float p2, float p7) {
    mavlink_message_t m;
    mavlink_msg_command_long_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
                                       (uint16_t)cmd, 0, p1, p2, 0, 0, 0, 0, p7);
    send_msg(&m);
}
void GcsLink::arm()                  { command(MAV_CMD_COMPONENT_ARM_DISARM, 1); }
void GcsLink::disarm(bool force)     { command(MAV_CMD_COMPONENT_ARM_DISARM, 0, force ? 21196.f : 0.f); }
void GcsLink::takeoff(float h)       { command(MAV_CMD_NAV_TAKEOFF, 0, 0, h); }
void GcsLink::land()                 { command(MAV_CMD_NAV_LAND); }
void GcsLink::save_params()          { command(MAV_CMD_PREFLIGHT_STORAGE, 1); }
void GcsLink::hold_position()        { command(MAV_CMD_NAV_LOITER_UNLIM); }
void GcsLink::go_to(double lat, double lon, float h) {
    mavlink_message_t m;
    mavlink_msg_command_int_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
                                      MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, MAV_CMD_DO_REPOSITION, 0, 0, -1, 0, 0, NAN,
                                      (int32_t)std::lround(lat * 1e7), (int32_t)std::lround(lon * 1e7), h >= 0 ? h : NAN);
    send_msg(&m);
}
// ---- missions ----
void GcsLink::send_up_count() {
    mavlink_message_t m;
    mavlink_msg_mission_count_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
                                        (uint16_t)up_.size(), (uint8_t)up_type_, 0);
    send_msg(&m);  last_tx_us_ = now_us_;
}
void GcsLink::send_up_item(int seq) {
    if (seq < 0 || seq >= (int)up_.size()) return;
    const UpItem& w = up_[seq];
    mavlink_message_t m;
    mavlink_msg_mission_item_int_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
        (uint16_t)seq, (uint8_t)w.frame, (uint16_t)w.cmd, 0, 1, w.p1, w.p2, 0, NAN,
        (int32_t)std::lround(w.lat * 1e7), (int32_t)std::lround(w.lon * 1e7), w.z, (uint8_t)up_type_);
    send_msg(&m);  last_tx_us_ = now_us_;
}
void GcsLink::send_download_request(int seq) {
    mavlink_message_t m;
    if (seq < 0) mavlink_msg_mission_request_list_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1, MAV_MISSION_TYPE_MISSION);
    else mavlink_msg_mission_request_int_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1, (uint16_t)seq, MAV_MISSION_TYPE_MISSION);
    send_msg(&m);  last_tx_us_ = now_us_;
}
void GcsLink::begin_upload(Upload u) {
    if (ms_.phase == MissionLink::Uploading) { waiting_.push_back(std::move(u));  return; }       // one at a time
    up_ = std::move(u.items);  up_type_ = u.type;  tries_ = 0;  ms_.phase = MissionLink::Uploading;  ms_.last_result = -1;  tx_next_ = 0;
    send_up_count();
}
void GcsLink::upload_mission(const std::vector<Waypoint>& w) {
    waiting_.clear();  ms_.phase = MissionLink::Idle;                  // a new plan replaces whatever was being sent
    Upload u;  u.type = MAV_MISSION_TYPE_MISSION;
    for (const Waypoint& p : w) {
        const wire::Item wi = wire::to_item(p);  const bool act = p.cmd != DoCmd::None;
        u.items.push_back({wi.cmd, act ? MAV_FRAME_MISSION : MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, wi.p1, wi.p2,
                           (act || p.land) ? 0.0f : p.height_m, p.lat_deg, p.lon_deg});
    }
    begin_upload(std::move(u));
}
void GcsLink::upload_fence(const GeoFence& f) {
    Upload u;  u.type = MAV_MISSION_TYPE_FENCE;
    for (int k = 0; k < f.nzones; ++k) {
        const FenceZone& z = f.zone[k];
        for (int i = z.first; i < z.first + z.count; ++i)
            u.items.push_back({z.keep_out ? MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION : MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                               MAV_FRAME_GLOBAL_INT, (float)z.count, 0, 0, f.lat[i], f.lon[i]});
    }
    begin_upload(std::move(u));
}
void GcsLink::upload_rally(const RallyList& r) {
    Upload u;  u.type = MAV_MISSION_TYPE_RALLY;
    for (int i = 0; i < r.n; ++i) u.items.push_back({MAV_CMD_NAV_RALLY_POINT, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0, 0, 0, r.lat[i], r.lon[i]});
    begin_upload(std::move(u));
}
void GcsLink::return_home()  { command(MAV_CMD_NAV_RETURN_TO_LAUNCH); }
void GcsLink::release_load() { command(MAV_CMD_DO_GRIPPER, 1, 0); }
void GcsLink::set_home(double lat, double lon) {
    mavlink_message_t m;
    mavlink_msg_command_int_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
                                      MAV_FRAME_GLOBAL_INT, MAV_CMD_DO_SET_HOME, 0, 0, 0, 0, 0, 0,
                                      (int32_t)std::lround(lat * 1e7), (int32_t)std::lround(lon * 1e7), 0);
    send_msg(&m);
}
void GcsLink::download_mission() {
    tries_ = 0;  ms_.phase = MissionLink::Downloading;  ms_.items.clear();  tx_next_ = -1;  send_download_request(-1);
}
void GcsLink::clear_mission() {
    mavlink_message_t m;
    mavlink_msg_mission_clear_all_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1, MAV_MISSION_TYPE_MISSION);
    send_msg(&m);  waiting_.clear();
}
void GcsLink::start_mission(int first) { command(MAV_CMD_MISSION_START, (float)first); }

void GcsLink::request_params() {
    params_.clear();  params_expected_ = 0;
    mavlink_message_t m;
    mavlink_msg_param_request_list_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1);
    send_msg(&m);
}
void GcsLink::sim_pose(int what, float roll_deg, float pitch_deg) { command(MAV_CMD_USER_1, (float)what, roll_deg, pitch_deg); }
void GcsLink::set_param(const std::string& name, float value) {
    char id[16] = {0};  std::memcpy(id, name.c_str(), std::min<size_t>(name.size(), 16));      // the MAVLink field is 16 characters and may have no terminator
    mavlink_message_t m;
    mavlink_msg_param_set_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
                                    id, value, MAV_PARAM_TYPE_REAL32);
    send_msg(&m);
}

void GcsLink::note_message(const void* mm, uint64_t now_us) {
    const mavlink_message_t& m = *(const mavlink_message_t*)mm;
    bytes_total_ += mavlink_msg_get_send_buffer_length(&m);  ++msgs_total_;
    const int key = (m.sysid << 8) | m.compid;
    bool known = false;
    for (auto& s : seqs_) if (s.first == key) { lost_ += (uint8_t)(m.seq - s.second - 1);  s.second = m.seq;  known = true; }
    if (!known) seqs_.push_back({key, (int)m.seq});
    MsgStat* st = nullptr;
    for (auto& s : stats_) if (s.id == m.msgid && s.sysid == m.sysid && s.compid == m.compid) st = &s;
    if (!st) { stats_.push_back(MsgStat());  st = &stats_.back();  st->id = m.msgid;  st->sysid = m.sysid;  st->compid = m.compid;  st->win_us = now_us; }
    ++st->count;  ++st->win_count;  st->last_us = now_us;  st->len = m.len;  st->seq = m.seq;
    const uint8_t* pl = (const uint8_t*)_MAV_PAYLOAD(&m);  st->payload.assign(pl, pl + m.len);
    if (now_us - st->win_us >= 1000000) { st->rate_hz = (double)st->win_count * 1e6 / (double)(now_us - st->win_us);  st->win_count = 0;  st->win_us = now_us; }
    if (bytes_win_us_ == 0) { bytes_win_us_ = now_us;  bytes_win_start_ = bytes_total_; }
    else if (now_us - bytes_win_us_ >= 1000000) { bytes_rate_ = (double)(bytes_total_ - bytes_win_start_) * 1e6 / (double)(now_us - bytes_win_us_);  bytes_win_us_ = now_us;  bytes_win_start_ = bytes_total_; }
}

void GcsLink::poll(uint64_t now_us) {
    now_us_ = now_us;
    if (hb_on_ && now_us >= next_hb_) {                  // the drone sends itself home when it stops hearing this
        mavlink_message_t hm;
        mavlink_msg_heartbeat_pack_chan(MY_SYS, MY_COMP, CHAN, &hm, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
        send_msg(&hm);  next_hb_ = now_us + 1000000;
    }
    if (ms_.phase != MissionLink::Idle && now_us - last_tx_us_ > 1000000) {          // no answer for a second: say it again
        if (++tries_ > 5) { ms_.phase = MissionLink::Idle;  ms_.last_result = -2;  ++ms_.result_serial;  log_.push_back("Mission: no answer from the drone"); }
        else if (ms_.phase == MissionLink::Uploading) { if (tx_next_ == 0) send_up_count();  else send_up_item(tx_next_ - 1); }
        else send_download_request(tx_next_);
    }
    uint8_t rx[512];
    for (size_t n; (n = wire_.recv(rx, sizeof rx)) > 0;) {
        for (size_t i = 0; i < n; ++i) {
            mavlink_message_t m;  mavlink_status_t status;
            const uint8_t r = mavlink_parse_char(CHAN, rx[i], &m, &status);
            if (r == MAVLINK_FRAMING_BAD_CRC) { ++bad_;  continue; }
            if (r != MAVLINK_FRAMING_OK) continue;
            note_message(&m, now_us);
            switch (m.msgid) {
            case MAVLINK_MSG_ID_HEARTBEAT: {
                mavlink_heartbeat_t h;  mavlink_msg_heartbeat_decode(&m, &h);
                if (h.type == MAV_TYPE_GCS) break;                         // another ground station on the same wire
                if (!(st_.seen && now_us - st_.last_heartbeat_us < 3000000)) streams_asked_ = false;      // the link was down: ask again
                st_.seen = true;  st_.last_heartbeat_us = now_us;  st_.sysid = m.sysid;
                if (h.autopilot != MAV_AUTOPILOT_GENERIC && !streams_asked_) { streams_asked_ = true;  request_sensor_streams(); }       // a board that is not ours (ArduPilot) sends only what it is asked for
                st_.armed = (h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;  st_.custom_mode = h.custom_mode;
                ++st_.n_heartbeat;  break; }
            case MAVLINK_MSG_ID_ATTITUDE: {
                mavlink_attitude_t a;  mavlink_msg_attitude_decode(&m, &a);
                st_.roll = a.roll;  st_.pitch = a.pitch;  st_.yaw = a.yaw;
                st_.rollspeed = a.rollspeed;  st_.pitchspeed = a.pitchspeed;  st_.yawspeed = a.yawspeed;
                ++st_.n_attitude;  break; }
            case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
                mavlink_global_position_int_t g;  mavlink_msg_global_position_int_decode(&m, &g);
                st_.lat_deg = g.lat * 1e-7;  st_.lon_deg = g.lon * 1e-7;  st_.alt_msl_m = g.alt * 1e-3;
                st_.rel_alt_m = g.relative_alt * 1e-3f;
                st_.vn = g.vx * 0.01f;  st_.ve = g.vy * 0.01f;  st_.vd = g.vz * 0.01f;
                st_.heading_deg = g.hdg * 0.01f;
                ++st_.n_position;  break; }
            case MAVLINK_MSG_ID_SYS_STATUS: {
                mavlink_sys_status_t s;  mavlink_msg_sys_status_decode(&m, &s);
                st_.volts = s.voltage_battery == UINT16_MAX ? 0.f : s.voltage_battery * 0.001f;
                st_.amps = s.current_battery < 0 ? 0.f : s.current_battery * 0.01f;
                st_.remaining_pct = s.battery_remaining;
                st_.baro_ok = (s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE) != 0;
                st_.gps_ok = (s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_GPS) != 0;
                st_.prearm_ok = (s.onboard_control_sensors_health & MAV_SYS_STATUS_PREARM_CHECK) != 0;
                ++st_.n_sys;  break; }
            case MAVLINK_MSG_ID_HOME_POSITION: {
                mavlink_home_position_t h;  mavlink_msg_home_position_decode(&m, &h);
                st_.have_home = true;  st_.home_lat_deg = h.latitude * 1e-7;  st_.home_lon_deg = h.longitude * 1e-7;  st_.home_alt_m = h.altitude * 1e-3;  break; }
            case MAVLINK_MSG_ID_POSITION_TARGET_GLOBAL_INT: {
                mavlink_position_target_global_int_t t;  mavlink_msg_position_target_global_int_decode(&m, &t);
                st_.have_target = true;  st_.target_lat_deg = t.lat_int * 1e-7;  st_.target_lon_deg = t.lon_int * 1e-7;  break; }
            case MAVLINK_MSG_ID_COMMAND_ACK: {
                mavlink_command_ack_t a;  mavlink_msg_command_ack_decode(&m, &a);
                ack_.command = a.command;  ack_.result = a.result;  ++ack_.serial;  break; }
            case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {                     // the drone wants item seq of ours
                mavlink_mission_request_int_t r;  mavlink_msg_mission_request_int_decode(&m, &r);
                if (ms_.phase == MissionLink::Uploading) { tx_next_ = r.seq + 1;  tries_ = 0;  send_up_item(r.seq); }
                break; }
            case MAVLINK_MSG_ID_MISSION_ACK: {
                mavlink_mission_ack_t a;  mavlink_msg_mission_ack_decode(&m, &a);
                if (ms_.phase == MissionLink::Uploading && a.mission_type != up_type_) break;      // an old answer
                if (ms_.phase == MissionLink::Downloading) ms_.items.clear();          // it refused to give us its list
                ms_.phase = MissionLink::Idle;  ms_.last_result = a.type;  ++ms_.result_serial;
                if (a.type != MAV_MISSION_ACCEPTED) waiting_.clear();
                else if (!waiting_.empty()) { Upload u = std::move(waiting_.front());  waiting_.pop_front();  begin_upload(std::move(u)); }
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
                Waypoint w;  wire::from_item({it.command, it.param1, it.param2}, w);
                w.lat_deg = it.x * 1e-7;  w.lon_deg = it.y * 1e-7;  w.height_m = it.z;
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
                mavlink_statustext_t t;  mavlink_msg_statustext_decode(&m, &t);
                char buf[51] = {0};  std::memcpy(buf, t.text, 50);
                log_.push_back(buf);  while (log_.size() > 50) log_.pop_front();
                char words[51] = {0};  std::memcpy(words, t.text, 50);
                texts_.push_back({++text_serial_, t.severity, words});  if (texts_.size() > 20) texts_.erase(texts_.begin());
                break; }
            case MAVLINK_MSG_ID_PARAM_VALUE: {
                mavlink_param_value_t p;  mavlink_msg_param_value_decode(&m, &p);
                char name[17] = {0};  std::memcpy(name, p.param_id, 16);
                params_expected_ = p.param_count;
                bool found = false;
                for (auto& e : params_) if (e.name == name) { e.value = p.param_value;  found = true; }
                if (!found) params_.push_back({name, p.param_value, p.param_index});
                break; }
            default: break;
            }
        }
    }
}
