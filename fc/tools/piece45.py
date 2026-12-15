#!/usr/bin/env python3
# piece 45: the flight code ready for the board: no memory requests, no exceptions, no file reading in it. Mission list and GPS history become fixed buffers.
# Safe: a file is changed only if every old text is found exactly once; a file that already has the change is skipped.
# Backups are kept next to each file as <name>.bak_piece45.
import sys, shutil
def patch(path, edits, done_mark=None, done_absent=None):
    s = open(path).read()
    if (done_mark is not None and done_mark in s) or (done_absent is not None and done_absent not in s):
        print(path, ": already applied, skipped"); return
    for old, new in edits:
        n = s.count(old)
        if n != 1:
            print(path, ": expected 1 match, found", n, "for:", old[:70].replace("\n", " ")); sys.exit(1)
    for old, new in edits: s = s.replace(old, new)
    shutil.copy(path, path + ".bak_piece45")
    open(path, "w").write(s)
    print(path, ": patched (", len(edits), "changes, backup", path + ".bak_piece45)")

patch('CMakeLists.txt', [
 (r'''endforeach()
add_library(flight ${FLIGHT_SRC})
''',
  r'''endforeach()
# Piece 45: these sources are what goes on the board. They are compiled without exceptions and without run-time type
# information, so nothing in them can throw, and a throw added later stops the build. (mixer_build.cpp is the one
# setup helper that may refuse a bad table; the board gets the finished table as constants.)
set_source_files_properties(${FLIGHT_SRC} PROPERTIES COMPILE_OPTIONS "-fno-exceptions;-fno-rtti")
list(APPEND FLIGHT_SRC vehicle/quad/mixer_build.cpp)
add_library(flight ${FLIGHT_SRC})
'''),
 (r'''quad_test(test_failsafe hal_sim flight)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
''',
  r'''quad_test(test_failsafe hal_sim flight)
quad_test(test_noalloc hal_sim flight)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
'''),
 (r'''         COMMAND sh -c "! grep -rnE 'quadsim|hal_sim|QuadSim|sim_sensors' ${CMAKE_SOURCE_DIR}/vehicle")

''',
  r'''         COMMAND sh -c "! grep -rnE 'quadsim|hal_sim|QuadSim|sim_sensors' ${CMAKE_SOURCE_DIR}/vehicle")
# Piece 45: and nothing in it that a microcontroller cannot have (memory requests, exceptions, files, printing).
add_test(NAME rule_flight_code_embedded
         COMMAND sh ${CMAKE_SOURCE_DIR}/tools/check_embedded.sh ${CMAKE_SOURCE_DIR})

'''),
], done_mark='# Piece 45: these sources are what goes on the board. They are compiled without exceptions and without run-time type')

patch('hal/imu_mount.h', [
 (r'''#include <cmath>
#include <stdexcept>
#include "cfg.h"
#include "quat.h"
''',
  r'''#include <cmath>
#include "quat.h"
'''),
 (r'''    Vec3 to_sensor(Vec3 body) const { return rotate(conj(q_body_from_sensor), body); }

    static ImuMount from_cfg(const Cfg& c) {
        const double D2R = 3.14159265358979 / 180.0;
        const double r = c.num("imu.mount_roll_deg"), p = c.num("imu.mount_pitch_deg"), y = c.num("imu.mount_yaw_deg");
        for (double a : {r, p, y})
            if (!std::isfinite(a) || std::fabs(a) > 360) throw std::runtime_error("imu.mount_*_deg must be between -360 and 360");
        ImuMount m;
        m.q_body_from_sensor = from_euler(r * D2R, p * D2R, y * D2R);
        m.gyro_offset  = {c.num("imu.gyro_offset_x_rads"), c.num("imu.gyro_offset_y_rads"), c.num("imu.gyro_offset_z_rads")};
        m.accel_offset = {c.num("imu.accel_offset_x_ms2"), c.num("imu.accel_offset_y_ms2"), c.num("imu.accel_offset_z_ms2")};
        return m;
    }
};
''',
  r'''    Vec3 to_sensor(Vec3 body) const { return rotate(conj(q_body_from_sensor), body); }
};
'''),
], done_absent='if (!std::isfinite(a) || std::fabs(a) > 360) throw std::runtime_error("imu.mount_*_deg must be between -360 and 360");')

patch('hal/mag_mount.h', [
 (r'''#include <cmath>
#include <stdexcept>
#include "cfg.h"
#include "quat.h"
''',
  r'''#include <cmath>
#include "quat.h"
'''),
 (r'''    Vec3 to_sensor(Vec3 body) const { return rotate(conj(q_body_from_sensor), body); }  // the opposite turn (simulator only)

    static MagMount from_cfg(const Cfg& c) {
        const double D2R = 3.14159265358979 / 180.0;
        const double r = c.num("mag.mount_roll_deg"), p = c.num("mag.mount_pitch_deg"), y = c.num("mag.mount_yaw_deg");
        for (double a : {r, p, y})
            if (!std::isfinite(a) || std::fabs(a) > 360) throw std::runtime_error("mag.mount_*_deg must be between -360 and 360");
        MagMount m;
        m.q_body_from_sensor = from_euler(r * D2R, p * D2R, y * D2R);
        m.offset = {c.num("mag.offset_x_ut"), c.num("mag.offset_y_ut"), c.num("mag.offset_z_ut")};
        return m;
    }
};
''',
  r'''    Vec3 to_sensor(Vec3 body) const { return rotate(conj(q_body_from_sensor), body); }  // the opposite turn (simulator only)
};
'''),
], done_absent='if (!std::isfinite(a) || std::fabs(a) > 360) throw std::runtime_error("mag.mount_*_deg must be between -360 and 360");')

patch('hal/run_setup.h', [
 (r'''#include "imu_mount.h"
#include "mag_model.h"
''',
  r'''#include "imu_mount.h"
#include "mount_cfg.h"
#include "mag_model.h"
'''),
 (r'''        r.seed    = seed_from_cfg(sim);
        r.mount   = ImuMount::from_cfg(vehicle);
        r.baro_rate_hz = baro_rate_from_cfg(vehicle);
''',
  r'''        r.seed    = seed_from_cfg(sim);
        r.mount   = imu_mount_from_cfg(vehicle);
        r.baro_rate_hz = baro_rate_from_cfg(vehicle);
'''),
 (r'''        r.mag_rate_hz = mag_rate_from_cfg(vehicle);
        r.mag_mount   = MagMount::from_cfg(vehicle);
        r.mag         = MagParams::from_cfg(sim);
''',
  r'''        r.mag_rate_hz = mag_rate_from_cfg(vehicle);
        r.mag_mount   = mag_mount_from_cfg(vehicle);
        r.mag         = MagParams::from_cfg(sim);
'''),
], done_mark='r.mag_mount   = mag_mount_from_cfg(vehicle);')

patch('tests/test_imu_mount.cpp', [
 (r'''#include "hal_sim.h"

''',
  r'''#include "hal_sim.h"
#include "mount_cfg.h"

'''),
 (r'''    { // 4) the file: default is not turned; angles are read; silly angles and missing lines are refused
        ImuMount d = ImuMount::from_cfg(Cfg(CFG_PATH));
        CHECK(near3(d.gyro_to_body({1, 2, 3}), {1, 2, 3}, 1e-12), "the vehicle file as shipped: chip axes equal body axes");
        ImuMount t = ImuMount::from_cfg(vehicle_plus("imu.mount_yaw_deg = 90"));
        CHECK(near3(t.gyro_to_body({1, 0, 0}), {0, 1, 0}, 1e-12), "yaw 90 written in the file is read as a turn");
        bool refused = false;  try { ImuMount::from_cfg(vehicle_plus("imu.mount_roll_deg = 999")); } catch (const std::exception&) { refused = true; }
        CHECK(refused, "an angle of 999 degrees is refused");
''',
  r'''    { // 4) the file: default is not turned; angles are read; silly angles and missing lines are refused
        ImuMount d = imu_mount_from_cfg(Cfg(CFG_PATH));
        CHECK(near3(d.gyro_to_body({1, 2, 3}), {1, 2, 3}, 1e-12), "the vehicle file as shipped: chip axes equal body axes");
        ImuMount t = imu_mount_from_cfg(vehicle_plus("imu.mount_yaw_deg = 90"));
        CHECK(near3(t.gyro_to_body({1, 0, 0}), {0, 1, 0}, 1e-12), "yaw 90 written in the file is read as a turn");
        bool refused = false;  try { imu_mount_from_cfg(vehicle_plus("imu.mount_roll_deg = 999")); } catch (const std::exception&) { refused = true; }
        CHECK(refused, "an angle of 999 degrees is refused");
'''),
], done_mark='bool refused = false;  try { imu_mount_from_cfg(vehicle_plus("imu.mount_roll_deg = 999")); } catch (const std::exception&) { refused = true; }')

patch('tests/test_mag_model.cpp', [
 (r'''#include "mag_model.h"

''',
  r'''#include "mag_model.h"
#include "mount_cfg.h"

'''),
 (r'''        CHECK(std::fabs(mag_rate_from_cfg(vc) - 100) < 1e-12, "the chip rate (100 Hz) is read from vehicle.cfg");
        MagMount mm = MagMount::from_cfg(vc);
        CHECK(close(mm.offset, Vec3{0, 0, 0}, 1e-15) && std::fabs(mm.q_body_from_sensor.w - 1) < 1e-12, "the mount in vehicle.cfg starts as no turn and no offset");
''',
  r'''        CHECK(std::fabs(mag_rate_from_cfg(vc) - 100) < 1e-12, "the chip rate (100 Hz) is read from vehicle.cfg");
        MagMount mm = mag_mount_from_cfg(vc);
        CHECK(close(mm.offset, Vec3{0, 0, 0}, 1e-15) && std::fabs(mm.q_body_from_sensor.w - 1) < 1e-12, "the mount in vehicle.cfg starts as no turn and no offset");
'''),
], done_mark='MagMount mm = mag_mount_from_cfg(vc);')

patch('tools/show_mag.cpp', [
 (r'''#include "mag_model.h"
#include "sensors.h"
''',
  r'''#include "mag_model.h"
#include "mount_cfg.h"
#include "sensors.h"
'''),
 (r'''        const MagParams mp = MagParams::from_cfg(sc);
        const MagMount mount = MagMount::from_cfg(vc);
        const double rate = mag_rate_from_cfg(vc);
''',
  r'''        const MagParams mp = MagParams::from_cfg(sc);
        const MagMount mount = mag_mount_from_cfg(vc);
        const double rate = mag_rate_from_cfg(vc);
'''),
], done_mark='const MagMount mount = mag_mount_from_cfg(vc);')

patch('vehicle/quad/mixer.cpp', [
 (r'''#include <cmath>
#include <stdexcept>

MixerTable make_mixer(const std::array<double, 4>& x, const std::array<double, 4>& y, const std::array<double, 4>& spin) {
    // The farthest motor from the centre sets the scale, so the biggest table entry is 1.
    double xh = 0, yh = 0;
    for (int i = 0; i < 4; ++i) {
        xh = std::max(xh, std::fabs(x[i]));
        yh = std::max(yh, std::fabs(y[i]));
    }
    if (xh <= 0 || yh <= 0) throw std::runtime_error("mixer: motor positions are all zero");

    MixerTable t;
    double sum_roll = 0, sum_pitch = 0, sum_yaw = 0;
    for (int i = 0; i < 4; ++i) {
        t.roll[i]  = -y[i] / yh;    // right-side motors (y > 0) slow down for a positive roll push
        t.pitch[i] =  x[i] / xh;    // front motors (x > 0) speed up for a positive pitch push
        t.yaw[i]   =  spin[i];      // counter-clockwise motors speed up for a positive yaw push
        sum_roll += t.roll[i];  sum_pitch += t.pitch[i];  sum_yaw += t.yaw[i];
    }
    // A push must never change the total thrust, so every row has to add up to zero.
    if (std::fabs(sum_roll) > 1e-9 || std::fabs(sum_pitch) > 1e-9 || std::fabs(sum_yaw) > 1e-9)
        throw std::runtime_error("mixer: a row does not add up to zero");
    return t;
}

''',
  r'''#include <cmath>

'''),
], done_absent='MixerTable make_mixer(const std::array<double, 4>& x, const std::array<double, 4>& y, const std::array<double, 4>& spin) {')

patch('vehicle/quad/mission.h', [
 (r'''};
''',
  r'''};

// The list itself: a fixed array, no memory is ever asked for (piece 45).
struct MissionList {
    Waypoint items[MISSION_MAX];
    int n = 0;
    int  size() const  { return n; }
    bool empty() const { return n == 0; }
    void clear()       { n = 0; }
    const Waypoint& operator[](int i) const { return items[i]; }
    const Waypoint* begin() const { return items; }
    const Waypoint* end() const   { return items + n; }
};
'''),
], done_mark='// The list itself: a fixed array, no memory is ever asked for (piece 45).')

patch('vehicle/quad/flight.h', [
 (r'''#include "height_est.h"
#include <vector>
#include "hal.h"
''',
  r'''#include "height_est.h"
#include <initializer_list>
#include "hal.h"
'''),
 (r'''    enum class MissionStart { Ok, NotArmed, NoGps, Empty, NotFlying, TooFar, BadCompass, OutsideFence };
    bool set_mission(const std::vector<Waypoint>& w) {       // refused while one is being flown
        if (mission_running_ || (int)w.size() > MISSION_MAX) return false;
        mission_ = w;  return true;
    }
    const std::vector<Waypoint>& mission() const { return mission_; }
    MissionStart start_mission(int first = 0);
''',
  r'''    enum class MissionStart { Ok, NotArmed, NoGps, Empty, NotFlying, TooFar, BadCompass, OutsideFence };
    template <class List>                                    // a std::vector, a std::array, ...: anything with size() and []
    bool set_mission(const List& w) {                        // refused while one is being flown
        if (mission_running_ || (int)w.size() > MISSION_MAX) return false;
        mission_.n = 0;  for (const Waypoint& p : w) mission_.items[mission_.n++] = p;
        return true;
    }
    bool set_mission(std::initializer_list<Waypoint> w) { return set_mission<std::initializer_list<Waypoint>>(w); }
    const MissionList& mission() const { return mission_; }
    MissionStart start_mission(int first = 0);
'''),
 (r'''    bool rtl_ = false, link_done_ = false, fence_out_ = false;
    std::vector<Waypoint> mission_;
    bool               mission_running_ = false, leg_started_ = false, mission_done_ = false;
''',
  r'''    bool rtl_ = false, link_done_ = false, fence_out_ = false;
    MissionList mission_;
    bool               mission_running_ = false, leg_started_ = false, mission_done_ = false;
'''),
], done_mark='template <class List>                                    // a std::vector, a std::array, ...: anything with size() and []')

patch('vehicle/quad/nav_est.h', [
 (r'''#include <cmath>
#include <deque>
#include "geo.h"
''',
  r'''#include <cmath>
#include "geo.h"
'''),
 (r'''        vn_ += an * dt;                         ve_ += ae * dt;
        hist_.push_back({imu.t_us, pn_, pe_, vn_, ve_});
        while (hist_.size() > 2 && imu.t_us - hist_.front().t_us > 1000000) hist_.pop_front();

''',
  r'''        vn_ += an * dt;                         ve_ += ae * dt;
        hist_push({imu.t_us, pn_, pe_, vn_, ve_});
        while (h_n_ > 2 && imu.t_us - hist_[h_first_].t_us > 1000000) { h_first_ = (h_first_ + 1) % HIST_N;  --h_n_; }

'''),
 (r'''            pn_ = pe_ = 0;  vn_ = s.vel_ned.x;  ve_ = s.vel_ned.y;  bn_ = be_ = 0;
            started_ = true;  last_fix_us_ = s.t_us;  hist_.clear();  return;
        }
''',
  r'''            pn_ = pe_ = 0;  vn_ = s.vel_ned.x;  ve_ = s.vel_ned.y;  bn_ = be_ = 0;
            started_ = true;  last_fix_us_ = s.t_us;  h_n_ = 0;  h_first_ = 0;  return;
        }
'''),
 (r'''        if (!was_healthy) {                                      // the GPS was gone and is back: believe it outright
            pn_ = pos.x;  pe_ = pos.y;  vn_ = s.vel_ned.x;  ve_ = s.vel_ned.y;  hist_.clear();  return;
        }
''',
  r'''        if (!was_healthy) {                                      // the GPS was gone and is back: believe it outright
            pn_ = pos.x;  pe_ = pos.y;  vn_ = s.vel_ned.x;  ve_ = s.vel_ned.y;  h_n_ = 0;  h_first_ = 0;  return;
        }
'''),
 (r'''        const uint64_t then = s.t_us > (uint64_t)(p_.gps_delay_s * 1e6) ? s.t_us - (uint64_t)(p_.gps_delay_s * 1e6) : 0;
        for (auto it = hist_.rbegin(); it != hist_.rend(); ++it)
            if (it->t_us <= then) { pn0 = it->pn;  pe0 = it->pe;  vn0 = it->vn;  ve0 = it->ve;  break; }
        const double ev_n = s.vel_ned.x - vn0, ev_e = s.vel_ned.y - ve0;
''',
  r'''        const uint64_t then = s.t_us > (uint64_t)(p_.gps_delay_s * 1e6) ? s.t_us - (uint64_t)(p_.gps_delay_s * 1e6) : 0;
        for (int k = h_n_ - 1; k >= 0; --k) {
            const H& h = hist_[(h_first_ + k) % HIST_N];
            if (h.t_us <= then) { pn0 = h.pn;  pe0 = h.pe;  vn0 = h.vn;  ve0 = h.ve;  break; }
        }
        const double ev_n = s.vel_ned.x - vn0, ev_e = s.vel_ned.y - ve0;
'''),
 (r'''    geo::Origin origin_;
    std::deque<H> hist_;
    double pn_ = 0, pe_ = 0, vn_ = 0, ve_ = 0, bn_ = 0, be_ = 0;
''',
  r'''    geo::Origin origin_;
    // the last second of where we believed we were, newest last. A fixed ring: when full, the oldest is dropped.
    static constexpr int HIST_N = 1024;
    H hist_[HIST_N];
    int h_first_ = 0, h_n_ = 0;
    void hist_push(const H& h) {
        if (h_n_ == HIST_N) { h_first_ = (h_first_ + 1) % HIST_N;  --h_n_; }
        hist_[(h_first_ + h_n_) % HIST_N] = h;  ++h_n_;
    }
    double pn_ = 0, pe_ = 0, vn_ = 0, ve_ = 0, bn_ = 0, be_ = 0;
'''),
], done_mark='while (h_n_ > 2 && imu.t_us - hist_[h_first_].t_us > 1000000) { h_first_ = (h_first_ + 1) % HIST_N;  --h_n_; }')

patch('link/mav_vehicle.cpp', [
 (r'''        if (!mine(r.target_system, r.target_component)) return;
        const std::vector<Waypoint>& list = flight.mission();
        if (r.mission_type != MAV_MISSION_TYPE_MISSION || r.seq >= list.size()) {
''',
  r'''        if (!mine(r.target_system, r.target_component)) return;
        const MissionList& list = flight.mission();
        if (r.mission_type != MAV_MISSION_TYPE_MISSION || r.seq >= list.size()) {
'''),
], done_mark='const MissionList& list = flight.mission();')
