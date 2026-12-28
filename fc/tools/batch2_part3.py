# tools/batch2_part3.py: changes for batch 2 (data only; tools/batch2.py applies them)
H = []
H.append(('link/mav_gcs.cpp', r'''    if (seq < 0 || seq >= (int)up_.size()) return;
    const Waypoint& w = up_[seq];
    mavlink_message_t m;
    mavlink_msg_mission_item_int_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
        (uint16_t)seq, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, w.land ? MAV_CMD_NAV_LAND : MAV_CMD_NAV_WAYPOINT, 0, 1, w.hold_s, 0, 0, NAN,
        (int32_t)std::lround(w.lat_deg * 1e7), (int32_t)std::lround(w.lon_deg * 1e7), w.land ? 0.0f : w.height_m, MAV_MISSION_TYPE_MISSION);
    send_msg(&m);  last_tx_us_ = now_us_;
''', r'''    if (seq < 0 || seq >= (int)up_.size()) return;
    const UpItem& w = up_[seq];
    mavlink_message_t m;
    mavlink_msg_mission_item_int_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
        (uint16_t)seq, (uint8_t)w.frame, (uint16_t)w.cmd, 0, 1, w.p1, w.p2, 0, NAN,
        (int32_t)std::lround(w.lat * 1e7), (int32_t)std::lround(w.lon * 1e7), w.z, (uint8_t)up_type_);
    send_msg(&m);  last_tx_us_ = now_us_;
'''))
H.append(('link/mav_gcs.cpp', r'''}
void GcsLink::upload_mission(const std::vector<Waypoint>& w) {
    up_ = w;  tries_ = 0;  ms_.phase = MissionLink::Uploading;  ms_.last_result = -1;  tx_next_ = 0;
    send_up_count();
}
''', r'''}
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
'''))
H.append(('link/mav_gcs.cpp', r'''    mavlink_msg_mission_clear_all_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1, MAV_MISSION_TYPE_MISSION);
    send_msg(&m);
}
''', r'''    mavlink_msg_mission_clear_all_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1, MAV_MISSION_TYPE_MISSION);
    send_msg(&m);  waiting_.clear();
}
'''))
H.append(('link/mav_gcs.cpp', r'''                mavlink_mission_ack_t a;  mavlink_msg_mission_ack_decode(&m, &a);
                if (ms_.phase == MissionLink::Downloading) ms_.items.clear();          // it refused to give us its list
                ms_.phase = MissionLink::Idle;  ms_.last_result = a.type;  ++ms_.result_serial;
                break; }
''', r'''                mavlink_mission_ack_t a;  mavlink_msg_mission_ack_decode(&m, &a);
                if (ms_.phase == MissionLink::Uploading && a.mission_type != up_type_) break;      // an old answer
                if (ms_.phase == MissionLink::Downloading) ms_.items.clear();          // it refused to give us its list
                ms_.phase = MissionLink::Idle;  ms_.last_result = a.type;  ++ms_.result_serial;
                if (a.type != MAV_MISSION_ACCEPTED) waiting_.clear();
                else if (!waiting_.empty()) { Upload u = std::move(waiting_.front());  waiting_.pop_front();  begin_upload(std::move(u)); }
                break; }
'''))
H.append(('link/mav_gcs.cpp', r'''                if (ms_.phase != MissionLink::Downloading || it.seq != (int)ms_.items.size()) break;
                Waypoint w;  w.lat_deg = it.x * 1e-7;  w.lon_deg = it.y * 1e-7;  w.height_m = it.z;  w.hold_s = it.param1;  w.land = it.command == MAV_CMD_NAV_LAND;
                ms_.items.push_back(w);  tries_ = 0;
''', r'''                if (ms_.phase != MissionLink::Downloading || it.seq != (int)ms_.items.size()) break;
                Waypoint w;  wire::from_item({it.command, it.param1, it.param2}, w);
                w.lat_deg = it.x * 1e-7;  w.lon_deg = it.y * 1e-7;  w.height_m = it.z;
                ms_.items.push_back(w);  tries_ = 0;
'''))
H.append(('libs/plan.h', r'''#include "mission.h"

''', r'''#include "mission.h"
#include "mission_wire.h"

'''))
H.append(('libs/plan.h', r'''
struct Point { float n = 0, e = 0, h = 6, hold = 0; };      // metres north, metres east, height above the start, seconds to wait there

''', r'''
struct Point { float n = 0, e = 0, h = 6, hold = 0;  float speed = 0, yaw = -1;  bool release = false; };
struct Shape { std::vector<float> n, e; };                  // a polygon on the map
struct Spot  { float n = 0, e = 0; };      // metres north, metres east, height above the start, seconds to wait there
                                                            // after it: speed for the leg to it (0 = keep), heading from it (-1 = keep), drop the load

'''))
H.append(('libs/plan.h', r'''    bool poly_on() const { return poly_n.size() >= 3; }
};
''', r'''    bool poly_on() const { return poly_n.size() >= 3; }
    std::vector<Shape> nogo;                                // areas the drone must stay out of
};
'''))
H.append(('libs/plan.h', r'''    Fence fence;
    int items() const { return (int)pts.size() + (land_at_end && !pts.empty() ? 1 : 0); }     // what the drone will hold
};

// ---------------------------------------------------------------- fence
''', r'''    Fence fence;
    int repeat = 0;                                          // fly the whole list this many extra times
    std::vector<Spot> rally;                                 // other places "return home" may go to
    int items() const {                                      // what the drone will hold
        if (pts.empty()) return 0;
        int k = (int)pts.size() + (land_at_end ? 1 : 0) + (repeat > 0 ? 1 : 0);
        for (const Point& q : pts) k += (q.speed > 0) + (q.yaw >= 0) + (q.release ? 1 : 0);
        return k;
    }
};

// ---------------------------------------------------------------- the list the drone gets
// Places come out as metres north / east in lat_deg / lon_deg; the sender turns them into degrees.
inline std::vector<Waypoint> expand(const Plan& p) {
    std::vector<Waypoint> out;
    auto act = [&](DoCmd c, float arg, int times) { Waypoint w;  w.cmd = c;  w.arg = arg;  w.times = times;  out.push_back(w); };
    for (const Point& q : p.pts) {
        if (q.speed > 0) act(DoCmd::Speed, std::clamp(q.speed, 0.5f, 15.0f), 0);
        Waypoint w;  w.lat_deg = q.n;  w.lon_deg = q.e;  w.height_m = std::clamp(q.h, 0.5f, 100.0f);  w.hold_s = std::max(0.0f, q.hold);  out.push_back(w);
        if (q.yaw >= 0) act(DoCmd::Yaw, std::min(q.yaw, 360.0f), 0);
        if (q.release) act(DoCmd::Release, 0, 0);
    }
    if (p.repeat > 0 && !p.pts.empty()) act(DoCmd::Jump, 0, std::min(p.repeat, 100));
    if (p.land_at_end && !p.pts.empty()) { Waypoint w;  w.lat_deg = p.pts.back().n;  w.lon_deg = p.pts.back().e;  w.land = true;  out.push_back(w); }
    return out;
}
// the other way, for a list from the drone or a file (places again as metres in lat_deg / lon_deg)
inline void collapse(const std::vector<Waypoint>& in, Plan& p) {
    p.pts.clear();  p.land_at_end = false;  p.repeat = 0;  float speed = 0;
    for (const Waypoint& w : in) {
        if (w.cmd == DoCmd::Speed) speed = w.arg;
        else if (w.cmd == DoCmd::Yaw) { if (!p.pts.empty()) p.pts.back().yaw = w.arg; }
        else if (w.cmd == DoCmd::Release) { if (!p.pts.empty()) p.pts.back().release = true; }
        else if (w.cmd == DoCmd::Jump) p.repeat = w.times;
        else if (w.land) p.land_at_end = true;
        else {
            Point q;  q.n = (float)(std::round(w.lat_deg * 10) / 10);  q.e = (float)(std::round(w.lon_deg * 10) / 10);
            q.h = w.height_m;  q.hold = w.hold_s;  q.speed = speed;  speed = 0;  p.pts.push_back(q);
        }
    }
}

// ---------------------------------------------------------------- fence
'''))
H.append(('libs/plan.h', r'''    if (f.poly_on() && !inside_poly(f, n, e)) return false;
    return true;
''', r'''    if (f.poly_on() && !inside_poly(f, n, e)) return false;
    for (const Shape& z : f.nogo) {
        if (z.n.size() < 3) continue;
        Fence t;  t.poly_n = z.n;  t.poly_e = z.e;
        if (inside_poly(t, n, e)) return false;
    }
    return true;
'''))
H.append(('libs/plan.h', r'''    for (const Point& q : p.pts) {
        const float d = std::hypot(q.n - n, q.e - e);
''', r'''    for (const Point& q : p.pts) {
        if (q.speed > 0) speed = std::clamp(q.speed, 0.5f, 15.0f);        // holds from here on
        const float d = std::hypot(q.n - n, q.e - e);
'''))
H.append(('libs/plan.h', r'''        r.max_range_m = std::max(r.max_range_m, std::hypot(n, e));  r.max_h = std::max(r.max_h, h);
    }
''', r'''        r.max_range_m = std::max(r.max_range_m, std::hypot(n, e));  r.max_h = std::max(r.max_h, h);
    }
    if (p.repeat > 0 && !p.pts.empty()) {                    // each repeat: back to the first point, then the whole list again
        float d = 0, t = 0, ln = p.pts.back().n, le = p.pts.back().e;
        for (const Point& q : p.pts) { const float leg = std::hypot(q.n - ln, q.e - le);  d += leg;  t += leg / speed + std::max(0.0f, q.hold);  ln = q.n;  le = q.e; }
        r.distance_m += d * (float)p.repeat;  r.time_s += t * (float)p.repeat;
    }
'''))
H.append(('libs/plan.h', r'''    if (f.poly_on() && !inside_poly(f, 0, 0)) add(-1, true, "the start is outside the polygon fence");
    float pn = 0, pe = 0, ph = 0;
''', r'''    if (f.poly_on() && !inside_poly(f, 0, 0)) add(-1, true, "the start is outside the polygon fence");
    {   size_t corners = f.poly_on() ? f.poly_n.size() : 0;  int shapes = f.poly_on() ? 1 : 0;
        for (const Shape& z : f.nogo) if (z.n.size() >= 3) { corners += z.n.size();  ++shapes; }
        if (corners > 64 || shapes > 8) add(-1, true, "the drone holds at most 8 fence shapes and 64 corners");
        if (p.rally.size() > 10) add(-1, true, "the drone holds at most 10 rally points");
        if (!inside_fence(f, 0, 0) && !(f.poly_on() && !inside_poly(f, 0, 0))) add(-1, true, "the start is in a no-go area");
        if (p.repeat > 0 && p.pts.size() > 1 && !inside_fence(f, p.pts.back().n, p.pts.back().e)) add(-1, true, "the repeat starts outside the fence");
    }
    float pn = 0, pe = 0, ph = 0;
'''))
H.append(('libs/plan.h', r'''        if (q.hold < 0) add(k, true, "wait time cannot be negative");
        if (!inside_fence(f, q.n, q.e)) add(k, true, "outside the fence");
        else {                                                         // both ends fine: does the straight leg still leave the fence?
''', r'''        if (q.hold < 0) add(k, true, "wait time cannot be negative");
        if (!inside_fence(f, q.n, q.e)) add(k, true, "outside the fence, or in a no-go area");
        else {                                                         // both ends fine: does the straight leg still leave the fence?
'''))
H.append(('libs/plan.h', r'''                const float t = (float)s / steps;
                if (!inside_fence(f, pn + (q.n - pn) * t, pe + (q.e - pe) * t)) { add(k, true, "the leg to this point leaves the fence"); break; }
            }
''', r'''                const float t = (float)s / steps;
                if (!inside_fence(f, pn + (q.n - pn) * t, pe + (q.e - pe) * t)) { add(k, true, "the leg to this point crosses the fence or a no-go area"); break; }
            }
'''))
H.append(('libs/plan.h', r'''    int seq = 1;  double lat = o.lat_deg, lon = o.lon_deg, alt;
    for (const Point& q : p.pts) {
        geo::from_local(Vec3{q.n, q.e, 0}, o, lat, lon, alt);
        std::snprintf(b, sizeof b, "%d\t0\t3\t16\t%.2f\t0\t0\t0\t%.8f\t%.8f\t%.2f\t1\n", seq++, std::max(0.0f, q.hold), lat, lon, q.h);  s += b;
    }
    if (p.land_at_end && !p.pts.empty()) { std::snprintf(b, sizeof b, "%d\t0\t3\t21\t0\t0\t0\t0\t%.8f\t%.8f\t0.00\t1\n", seq++, lat, lon);  s += b; }
    return s;
''', r'''    int seq = 1;  double lat = o.lat_deg, lon = o.lon_deg, alt;
    for (const Waypoint& w : expand(p)) {
        const wire::Item wi = wire::to_item(w);
        if (w.cmd != DoCmd::None) {                        // an action: no place. A jump counts items the way the file does (home is 0)
            const float p1 = w.cmd == DoCmd::Jump ? wi.p1 + 1 : wi.p1;
            std::snprintf(b, sizeof b, "%d\t0\t2\t%d\t%.2f\t%.2f\t0\t0\t0\t0\t0\t1\n", seq++, wi.cmd, p1, wi.p2);  s += b;  continue;
        }
        geo::from_local(Vec3{w.lat_deg, w.lon_deg, 0}, o, lat, lon, alt);
        std::snprintf(b, sizeof b, "%d\t0\t3\t%d\t%.2f\t0\t0\t0\t%.8f\t%.8f\t%.2f\t1\n", seq++, wi.cmd, wi.p1, lat, lon, w.land ? 0.0f : w.height_m);  s += b;
    }
    return s;
'''))
