# tools/batch2_part2.py: changes for batch 2 (data only; tools/batch2.py applies them)
H = []
H.append(('link/mav_vehicle.cpp', r'''#include "param_table.h"

''', r'''#include "param_table.h"
#include "mission_wire.h"

'''))
H.append(('link/mav_vehicle.cpp', r'''    mavlink_message_t m;
    mavlink_msg_mission_request_int_pack_chan((uint8_t)sysid_, COMP, CHAN, &m, (uint8_t)up_sys_, (uint8_t)up_comp_, (uint16_t)seq, MAV_MISSION_TYPE_MISSION);
    send_msg(&m);  up_last_us_ = now_us_;
''', r'''    mavlink_message_t m;
    mavlink_msg_mission_request_int_pack_chan((uint8_t)sysid_, COMP, CHAN, &m, (uint8_t)up_sys_, (uint8_t)up_comp_, (uint16_t)seq, (uint8_t)up_type_);
    send_msg(&m);  up_last_us_ = now_us_;
'''))
H.append(('link/mav_vehicle.cpp', r'''    // ---- 2) a change of state is worth a sentence ----
    const bool armed = flight.armed();  const int mode = (int)flight.mode();
''', r'''    // ---- 2) a change of state is worth a sentence ----
    if (flight.release_serial() != prev_release_) { prev_release_ = flight.release_serial();  say(MAV_SEVERITY_NOTICE, "Load released"); }
    const bool armed = flight.armed();  const int mode = (int)flight.mode();
'''))
H.append(('link/mav_vehicle.cpp', r'''            up_active_ = false;  say(MAV_SEVERITY_WARNING, "Mission upload timed out");
            mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, (uint8_t)up_sys_, (uint8_t)up_comp_, MAV_MISSION_OPERATION_CANCELLED, MAV_MISSION_TYPE_MISSION, 0);  out(m);
        } else request_item(up_next_);                                    // ask again: the answer may have been lost
''', r'''            up_active_ = false;  say(MAV_SEVERITY_WARNING, "Mission upload timed out");
            mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, (uint8_t)up_sys_, (uint8_t)up_comp_, MAV_MISSION_OPERATION_CANCELLED, (uint8_t)up_type_, 0);  out(m);
        } else request_item(up_next_);                                    // ask again: the answer may have been lost
'''))
H.append(('link/mav_vehicle.cpp', r'''            }
        } else if (c.command == MAV_CMD_PREFLIGHT_STORAGE) {
''', r'''            }
        } else if (c.command == MAV_CMD_NAV_RETURN_TO_LAUNCH) {
            if (!flight.armed()) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Return refused: not armed"); }
            else if (flight.return_home()) result = MAV_RESULT_ACCEPTED;
            else { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Return refused: no clear way home"); }
        } else if (c.command == MAV_CMD_DO_GRIPPER) {
            if (c.param2 == 0.0f) { flight.release();  result = MAV_RESULT_ACCEPTED; }
            else result = MAV_RESULT_DENIED;
        } else if (c.command == MAV_CMD_PREFLIGHT_STORAGE) {
'''))
H.append(('link/mav_vehicle.cpp', r'''        uint8_t result = MAV_RESULT_UNSUPPORTED;
        if (c.command == MAV_CMD_DO_REPOSITION) {
            const double lat = c.x * 1e-7, lon = c.y * 1e-7;
''', r'''        uint8_t result = MAV_RESULT_UNSUPPORTED;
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
'''))
H.append(('link/mav_vehicle.cpp', r'''                else if (flight.params().fence_radius > 0 && std::hypot(n, e) > flight.params().fence_radius) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: outside the fence"); }
                else if (flight.go_to(n, e)) {
''', r'''                else if (flight.params().fence_radius > 0 && std::hypot(n, e) > flight.params().fence_radius) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: outside the fence"); }
                else if (!flight.path_clear(n, e)) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: a no-go fence is in the way"); }
                else if (flight.go_to(n, e)) {
'''))
H.append(('link/mav_vehicle.cpp', r'''        auto ack = [&](int type) { mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, (uint8_t)type, c.mission_type, 0);  out(m); };
        if (c.mission_type != MAV_MISSION_TYPE_MISSION) { ack(MAV_MISSION_UNSUPPORTED);  break; }      // fences and rally points: not here
        if (flight.mission_running()) { ack(MAV_MISSION_DENIED);  say(MAV_SEVERITY_WARNING, "Mission upload refused: one is running");  break; }
        if (c.count > MISSION_MAX) { ack(MAV_MISSION_NO_SPACE);  say(MAV_SEVERITY_WARNING, "Mission upload refused: too many items");  break; }
        if (c.count == 0) { flight.set_mission({});  ack(MAV_MISSION_ACCEPTED);  break; }
        up_.clear();  up_count_ = c.count;  up_next_ = 0;  up_tries_ = 0;  up_active_ = true;  up_sys_ = in.sysid;  up_comp_ = in.compid;
''', r'''        auto ack = [&](int type) { mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, (uint8_t)type, c.mission_type, 0);  out(m); };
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
'''))
H.append(('link/mav_vehicle.cpp', r'''        mavlink_mission_item_int_t it;  mavlink_msg_mission_item_int_decode(&in, &it);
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
''', r'''        mavlink_mission_item_int_t it;  mavlink_msg_mission_item_int_decode(&in, &it);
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
'''))
H.append(('link/mav_vehicle.cpp', r'''        const bool cur = flight.mission_running() && flight.mission_index() == (int)r.seq;
        mavlink_msg_mission_item_int_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, r.seq, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            w.land ? MAV_CMD_NAV_LAND : MAV_CMD_NAV_WAYPOINT, cur ? 1 : 0, 1, w.hold_s, 0, 0, NAN,
            (int32_t)std::lround(w.lat_deg * 1e7), (int32_t)std::lround(w.lon_deg * 1e7), w.land ? 0.0f : w.height_m, MAV_MISSION_TYPE_MISSION);
        out(m);
''', r'''        const bool cur = flight.mission_running() && flight.mission_index() == (int)r.seq;
        const wire::Item wi = wire::to_item(w);
        mavlink_msg_mission_item_int_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, r.seq,
            w.cmd == DoCmd::None ? MAV_FRAME_GLOBAL_RELATIVE_ALT_INT : MAV_FRAME_MISSION,
            (uint16_t)wi.cmd, cur ? 1 : 0, 1, wi.p1, wi.p2, 0, NAN,
            (int32_t)std::lround(w.lat_deg * 1e7), (int32_t)std::lround(w.lon_deg * 1e7), (w.land || w.cmd != DoCmd::None) ? 0.0f : w.height_m, MAV_MISSION_TYPE_MISSION);
        out(m);
'''))
H.append(('link/mav_vehicle.cpp', r'''        int type = MAV_MISSION_ACCEPTED;
        if (c.mission_type != MAV_MISSION_TYPE_MISSION && c.mission_type != MAV_MISSION_TYPE_ALL) type = MAV_MISSION_UNSUPPORTED;
        else if (flight.mission_running()) { type = MAV_MISSION_DENIED;  say(MAV_SEVERITY_WARNING, "Clear refused: a mission is running"); }
        else { flight.set_mission({});  up_active_ = false; }
        mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, (uint8_t)type, c.mission_type, 0);  out(m);
''', r'''        int type = MAV_MISSION_ACCEPTED;
        const bool all = c.mission_type == MAV_MISSION_TYPE_ALL;
        if (flight.mission_running()) { type = MAV_MISSION_DENIED;  say(MAV_SEVERITY_WARNING, "Clear refused: a mission is running"); }
        else {
            if (all || c.mission_type == MAV_MISSION_TYPE_MISSION) flight.set_mission({});
            if (all || c.mission_type == MAV_MISSION_TYPE_FENCE) flight.set_fence(GeoFence{});
            if (all || c.mission_type == MAV_MISSION_TYPE_RALLY) flight.set_rally(RallyList{});
            up_active_ = false;
        }
        mavlink_msg_mission_ack_pack_chan(sys, COMP, CHAN, &m, in.sysid, in.compid, (uint8_t)type, c.mission_type, 0);  out(m);
'''))
H.append(('link/mav_gcs.h', r'''#include <vector>
#include "mission.h"
''', r'''#include <vector>
#include "geofence.h"
#include "mission.h"
'''))
H.append(('link/mav_gcs.h', r'''    void upload_mission(const std::vector<Waypoint>& w);   // send a list (the answer arrives as mission().last_result)
    void download_mission();                             // ask for the drone's list (arrives as mission().items)
''', r'''    void upload_mission(const std::vector<Waypoint>& w);   // send a list (the answer arrives as mission().last_result)
    void upload_fence(const GeoFence& f);                // sent after whatever is still being sent
    void upload_rally(const RallyList& r);
    void set_home(double lat_deg, double lon_deg);       // where "return home" goes
    void return_home();
    void release_load();                                 // open the servo / gripper
    void download_mission();                             // ask for the drone's list (arrives as mission().items)
'''))
H.append(('link/mav_gcs.h', r'''    bool hb_on_ = true;  uint64_t next_hb_ = 0;
    std::vector<Waypoint> up_;  int tx_next_ = 0, tries_ = 0, dl_count_ = 0;  uint64_t now_us_ = 0, last_tx_us_ = 0;
};
''', r'''    bool hb_on_ = true;  uint64_t next_hb_ = 0;
    struct UpItem { int cmd = 0, frame = 0;  float p1 = 0, p2 = 0, z = 0;  double lat = 0, lon = 0; };
    struct Upload { int type = 0;  std::vector<UpItem> items; };     // 0 = mission, 1 = fence, 2 = rally
    void begin_upload(Upload u);
    std::deque<Upload> waiting_;  std::vector<UpItem> up_;  int up_type_ = 0;
    int tx_next_ = 0, tries_ = 0, dl_count_ = 0;  uint64_t now_us_ = 0, last_tx_us_ = 0;
};
'''))
H.append(('link/mav_gcs.cpp', r'''#include "mavlink.h"

''', r'''#include "mavlink.h"
#include "mission_wire.h"

'''))
H.append(('link/mav_gcs.cpp', r'''    mavlink_msg_mission_count_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
                                        (uint16_t)up_.size(), MAV_MISSION_TYPE_MISSION, 0);
    send_msg(&m);  last_tx_us_ = now_us_;
''', r'''    mavlink_msg_mission_count_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
                                        (uint16_t)up_.size(), (uint8_t)up_type_, 0);
    send_msg(&m);  last_tx_us_ = now_us_;
'''))
