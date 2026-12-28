# tools/batch2_part1.py: changes for batch 2 (data only; tools/batch2.py applies them)
H = []
H.append(('vehicle/quad/mission.h', r'''#pragma once

constexpr int MISSION_MAX = 200;         // longest mission accepted

''', r'''#pragma once
#include <cstdint>

constexpr int MISSION_MAX = 200;         // longest mission accepted

// Most items are places to fly to. The others do something on the spot and go straight on to the next item.
enum class DoCmd : uint8_t { None, Speed, Yaw, Release, Jump };

'''))
H.append(('vehicle/quad/mission.h', r'''    bool   land = false;                 // true: come down here and switch the motors off (the last item)
};
''', r'''    bool   land = false;                 // true: come down here and switch the motors off (the last item)
    DoCmd  cmd = DoCmd::None;            // not None: no place to fly to, just do this
    float  arg = 0;                      // Speed: m/s. Yaw: degrees from north. Jump: the item to go back to
    int    times = 0;                    // Jump: how many times to go back
};
'''))
H.append(('vehicle/quad/flight.h', r'''#include "height_est.h"
#include <initializer_list>
''', r'''#include "height_est.h"
#include "geofence.h"
#include <initializer_list>
'''))
H.append(('vehicle/quad/flight.h', r'''        throttle_ = throttle;  q_target_ = from_euler(roll, pitch, yaw);  attitude_mode_ = true;
        roll_cmd_ = roll;  pitch_cmd_ = pitch;  yaw_cmd_ = yaw;
''', r'''        throttle_ = throttle;  q_target_ = from_euler(roll, pitch, yaw);  attitude_mode_ = true;
        if (!mission_running_ && std::fabs(yaw - yaw_cmd_) > 0.02) yaw_fixed_ = false;     // the pilot turned: forget the mission's heading
        roll_cmd_ = roll;  pitch_cmd_ = pitch;  yaw_cmd_ = yaw;
'''))
H.append(('vehicle/quad/flight.h', r'''    void arm()    { waiting_ = p_.idle_until_takeoff;  armed_ = true;  height_.reset(p_.hover_throttle);  user_reset(); }
    void disarm() { armed_ = false;  mode_ = Mode::Stick;  pos_mode_ = PosMode::Off;  auto_hold_ = false;  mission_running_ = false; }
    bool armed() const { return armed_; }
''', r'''    void arm()    { waiting_ = p_.idle_until_takeoff;  armed_ = true;  height_.reset(p_.hover_throttle);  user_reset(); }
    void disarm() { yaw_fixed_ = false;  armed_ = false;  mode_ = Mode::Stick;  pos_mode_ = PosMode::Off;  auto_hold_ = false;  mission_running_ = false; }
    bool armed() const { return armed_; }
'''))
H.append(('vehicle/quad/flight.h', r'''
    void takeoff_to(double height_m) { arm();  waiting_ = false;  target_m_ = height_m;  mode_ = Mode::TakingOff;  auto_hold_ = true;  mission_running_ = false; }   // and stay over the spot, as soon as the GPS is up
    void land()                      { mode_ = Mode::Landing;  landed_still_s_ = 0;  mission_running_ = false; }
''', r'''
    void takeoff_to(double height_m) { arm();  yaw_fixed_ = false;  waiting_ = false;  target_m_ = height_m;  mode_ = Mode::TakingOff;  auto_hold_ = true;  mission_running_ = false; }   // and stay over the spot, as soon as the GPS is up
    void land()                      { mode_ = Mode::Landing;  landed_still_s_ = 0;  mission_running_ = false; }
'''))
H.append(('vehicle/quad/flight.h', r'''    bool go_to(double north_m, double east_m) {              // fly to a spot (metres north / east of the first GPS fix)
        if (!nav_.ready()) return false;
        pos_n_ = north_m;  pos_e_ = east_m;  pos_mode_ = PosMode::GoTo;  pos_ctrl_.reset();  auto_hold_ = false;  mission_running_ = false;  return true;
    }
    void free_position() { pos_mode_ = PosMode::Off;  auto_hold_ = false;  mission_running_ = false; }
    PosMode pos_mode() const { return pos_mode_; }
''', r'''    bool go_to(double north_m, double east_m) {              // fly to a spot (metres north / east of the first GPS fix)
        if (!nav_.ready() || !path_clear(north_m, east_m)) return false;
        pos_n_ = north_m;  pos_e_ = east_m;  pos_mode_ = PosMode::GoTo;  pos_ctrl_.reset();  auto_hold_ = false;  mission_running_ = false;  return true;
    }
    void free_position() { yaw_fixed_ = false;  pos_mode_ = PosMode::Off;  auto_hold_ = false;  mission_running_ = false; }
    PosMode pos_mode() const { return pos_mode_; }
'''))
H.append(('vehicle/quad/flight.h', r'''    void report_link_age_s(double s)    { link_age_ = s; }      // -1 = the ground station has never been heard (then no link failsafe)
    bool return_home() {                                        // fly back over the launch point, then land
        if (!nav_.healthy()) return false;
        if (!go_to(0, 0)) return false;
        rtl_ = true;  return true;
    }
    bool returning_home() const { return rtl_; }
''', r'''    void report_link_age_s(double s)    { link_age_ = s; }      // -1 = the ground station has never been heard (then no link failsafe)
    bool return_home();                                         // fly to home or the nearest rally point, then land
    void set_home(double north_m, double east_m) { home_n_ = north_m;  home_e_ = east_m; }
    double home_north() const { return home_n_; }
    double home_east() const { return home_e_; }

    // ---- shapes to stay in or out of, rally points, the load release ----
    bool set_fence(const GeoFence& f) { if (mission_running_) return false;  fence_ = f;  local_stale_ = true;  zone_out_ = false;  return true; }
    bool set_rally(const RallyList& r) { if (mission_running_) return false;  rally_ = r;  return true; }
    const GeoFence& fence() const { return fence_; }
    const RallyList& rally() const { return rally_; }
    bool path_clear(double north_m, double east_m);             // may it fly there in a straight line from here?
    void release() { ++release_serial_; }                       // the servo or gripper: whoever owns the hardware watches the count
    long release_serial() const { return release_serial_; }
    bool returning_home() const { return rtl_; }
'''))
H.append(('vehicle/quad/flight.h', r'''    void run_mission(double dt);
    bool imu_ok_ = false;
''', r'''    void run_mission(double dt);
    void refresh_fence();                                    // the shapes in metres, once there is a map
    void fence_step();
    GeoFence fence_;  LocalFence local_;  RallyList rally_;
    bool local_stale_ = false, zone_out_ = false, yaw_fixed_ = false;
    double safe_n_ = 0, safe_e_ = 0, home_n_ = 0, home_e_ = 0, rtl_n_ = 0, rtl_e_ = 0, yaw_mission_ = 0, speed_mission_ = 0;
    uint8_t jumped_[MISSION_MAX] = {};
    long release_serial_ = 0;
    bool imu_ok_ = false;
'''))
H.append(('vehicle/quad/flight.cpp', r'''        // Going home: over the launch point, land. (Any other command ends the trip home.)
        if (rtl_ && !(pos_mode_ == PosMode::GoTo && pos_n_ == 0 && pos_e_ == 0)) rtl_ = false;
        if (rtl_ && std::hypot(nav_.north_m(), nav_.east_m()) < p_.wp_radius) { rtl_ = false;  land(); }
        // Fence: leaving the circle or the height limit stops the drone where it is (once for each time it leaves).
''', r'''        // Going home: over the launch point, land. (Any other command ends the trip home.)
        if (rtl_ && !(pos_mode_ == PosMode::GoTo && pos_n_ == rtl_n_ && pos_e_ == rtl_e_)) rtl_ = false;
        if (rtl_ && std::hypot(nav_.north_m() - rtl_n_, nav_.east_m() - rtl_e_) < p_.wp_radius) { rtl_ = false;  land(); }
        fence_step();
        // Fence: leaving the circle or the height limit stops the drone where it is (once for each time it leaves).
'''))
H.append(('vehicle/quad/flight.cpp', r'''            double an, ae;
            pos_ctrl_.update(nav_.north_m(), nav_.east_m(), nav_.vel_n(), nav_.vel_e(), pos_n_, pos_e_, dt, an, ae);
''', r'''            double an, ae;
            PosParams pp = p_.pos;                       // a mission may ask for its own speed
            if (mission_running_ && speed_mission_ > 0) pp.speed_max = speed_mission_;
            pos_ctrl_.set_params(pp);
            pos_ctrl_.update(nav_.north_m(), nav_.east_m(), nav_.vel_n(), nav_.vel_e(), pos_n_, pos_e_, dt, an, ae);
'''))
H.append(('vehicle/quad/flight.cpp', r'''            const double rgt = -an * std::sin(yaw) + ae * std::cos(yaw);
            q_target_ = from_euler(std::atan(rgt / 9.80665), -std::atan(fwd / 9.80665), yaw_cmd_);    // nose DOWN = pitch minus = forward
            attitude_mode_ = true;
''', r'''            const double rgt = -an * std::sin(yaw) + ae * std::cos(yaw);
            q_target_ = from_euler(std::atan(rgt / 9.80665), -std::atan(fwd / 9.80665), yaw_fixed_ ? yaw_mission_ : yaw_cmd_);    // nose DOWN = pitch minus = forward
            attitude_mode_ = true;
'''))
H.append(('vehicle/quad/flight.cpp', r'''            pos_ctrl_.reset();
            q_target_ = from_euler(roll_cmd_, pitch_cmd_, yaw_cmd_);          // no GPS: just stay level as told
        }
''', r'''            pos_ctrl_.reset();
            q_target_ = from_euler(roll_cmd_, pitch_cmd_, yaw_fixed_ ? yaw_mission_ : yaw_cmd_);          // no GPS: just stay level as told
        }
'''))
H.append(('vehicle/quad/flight.cpp', r'''    if (p_.arm_check > 0.5 && !compass_ok()) return MissionStart::BadCompass;
    for (const Waypoint& w : mission_) {
        double n, e;  nav_.to_local(w.lat_deg, w.lon_deg, n, e);
        if (!(w.land && w.lat_deg == 0 && w.lon_deg == 0) && std::hypot(n, e) > 2000) return MissionStart::TooFar;
''', r'''    if (p_.arm_check > 0.5 && !compass_ok()) return MissionStart::BadCompass;
    refresh_fence();
    double pn = nav_.north_m(), pe = nav_.east_m();                     // walk the legs against the shapes
    for (const Waypoint& w : mission_) {
        if (w.cmd == DoCmd::Jump) {                                     // the leg back to where it jumps
            const int to = (int)w.arg;
            for (int k = to; k >= 0 && k < mission_.size(); ++k) {
                const Waypoint& t = mission_[k];
                if (t.cmd != DoCmd::None || (t.lat_deg == 0 && t.lon_deg == 0)) continue;
                double n, e;  nav_.to_local(t.lat_deg, t.lon_deg, n, e);
                if (!local_.path_ok(pn, pe, n, e)) return MissionStart::OutsideFence;
                break;
            }
        }
        if (w.cmd != DoCmd::None) continue;
        double n, e;  nav_.to_local(w.lat_deg, w.lon_deg, n, e);
        if (!(w.land && w.lat_deg == 0 && w.lon_deg == 0)) { if (!local_.path_ok(pn, pe, n, e)) return MissionStart::OutsideFence;  pn = n;  pe = e; }
        if (!(w.land && w.lat_deg == 0 && w.lon_deg == 0) && std::hypot(n, e) > 2000) return MissionStart::TooFar;
'''))
H.append(('vehicle/quad/flight.cpp', r'''    }
    mission_running_ = true;  mission_done_ = false;  mission_idx_ = first;  leg_started_ = false;  wait_s_ = 0;  auto_hold_ = false;
''', r'''    }
    for (auto& j : jumped_) j = 0;
    speed_mission_ = 0;  yaw_fixed_ = false;
    mission_running_ = true;  mission_done_ = false;  mission_idx_ = first;  leg_started_ = false;  wait_s_ = 0;  auto_hold_ = false;
'''))
H.append(('vehicle/quad/flight.cpp', r'''    const Waypoint& w = mission_[mission_idx_];
    if (!leg_started_) {                                              // set the target once per leg
''', r'''    const Waypoint& w = mission_[mission_idx_];
    if (w.cmd != DoCmd::None) {                                       // an action: do it now, move on (one item per step)
        int next = mission_idx_ + 1;
        if (w.cmd == DoCmd::Speed) speed_mission_ = std::clamp((double)w.arg, 0.5, 15.0);
        if (w.cmd == DoCmd::Yaw) { yaw_mission_ = w.arg * 0.017453292519943295;  yaw_fixed_ = true; }
        if (w.cmd == DoCmd::Release) release();
        if (w.cmd == DoCmd::Jump && (int)w.arg >= 0 && (int)w.arg < mission_idx_ && jumped_[mission_idx_] < w.times) { ++jumped_[mission_idx_];  next = (int)w.arg; }
        reached_seq_ = mission_idx_;  ++reached_serial_;  leg_started_ = false;
        if (next >= mission_.size()) { mission_running_ = false;  mission_done_ = true; }
        else mission_idx_ = next;
        return;
    }
    if (!leg_started_) {                                              // set the target once per leg
'''))
H.append(('vehicle/quad/flight.cpp', r'''    return "?";
}
''', r'''    return "?";
}

// ---- home, rally points and shapes ----
void Flight::refresh_fence() {
    if (!local_stale_ || !nav_.ready()) return;
    for (int i = 0; i < fence_.npts; ++i) nav_.to_local(fence_.lat[i], fence_.lon[i], local_.n[i], local_.e[i]);
    for (int k = 0; k < fence_.nzones; ++k) local_.zone[k] = fence_.zone[k];
    local_.nzones = fence_.nzones;  local_stale_ = false;
    safe_n_ = nav_.north_m();  safe_e_ = nav_.east_m();
}

bool Flight::path_clear(double north_m, double east_m) {
    refresh_fence();
    return local_.path_ok(nav_.north_m(), nav_.east_m(), north_m, east_m);
}

bool Flight::return_home() {
    if (!nav_.healthy()) return false;
    double best = 1e18, bn = 0, be = 0;
    auto consider = [&](double n, double e) {                  // the nearest place that can be reached in a straight line
        const double d = std::hypot(n - nav_.north_m(), e - nav_.east_m());
        if (d < best && path_clear(n, e)) { best = d;  bn = n;  be = e; }
    };
    consider(home_n_, home_e_);
    for (int i = 0; i < rally_.n; ++i) { double n, e;  nav_.to_local(rally_.lat[i], rally_.lon[i], n, e);  consider(n, e); }
    if (best > 1e17 || !go_to(bn, be)) return false;
    rtl_n_ = bn;  rtl_e_ = be;  rtl_ = true;  return true;
}

// Flying towards a shape it must not cross: stop at the last good spot. It looks ahead by the distance needed to stop.
void Flight::fence_step() {
    refresh_fence();
    if (local_.nzones == 0 || !nav_.healthy() || mode_ == Mode::Landing || height_m() < 0.5) return;
    const double n = nav_.north_m(), e = nav_.east_m(), vn = nav_.vel_n(), ve = nav_.vel_e(), v = std::hypot(vn, ve);
    const double ahead = 0.4 + v / 5.0;                        // seconds: reaction time plus braking at 2.5 m/s^2
    const bool here = local_.allowed(n, e), there = local_.allowed(n + vn * ahead, e + ve * ahead);
    if (here && there) {
        safe_n_ = n;  safe_e_ = e;
        if (v < 0.5) zone_out_ = false;
    } else if (!zone_out_ && !rtl_) {
        zone_out_ = true;  ++failsafe_serial_;  failsafe_text_ = "no-go fence, stopping";
        pos_n_ = safe_n_;  pos_e_ = safe_e_;  pos_mode_ = PosMode::GoTo;  pos_ctrl_.reset();  auto_hold_ = false;  mission_running_ = false;
    }
}
'''))
H.append(('link/mav_vehicle.h', r'''    std::vector<Waypoint> up_;
    bool up_active_ = false;  int up_count_ = 0, up_next_ = 0, up_tries_ = 0, up_sys_ = 0, up_comp_ = 0;
''', r'''    std::vector<Waypoint> up_;
    int up_type_ = 0, corners_left_ = 0;  GeoFence up_fence_;  RallyList up_rally_;     // 0 = mission, 1 = fence, 2 = rally
    long prev_release_ = 0;
    bool up_active_ = false;  int up_count_ = 0, up_next_ = 0, up_tries_ = 0, up_sys_ = 0, up_comp_ = 0;
'''))
