#!/usr/bin/env python3
# piece 40: GPS in the flight code, position hold, fly-to, compass heading, and the link/ground-station parts for them.
# Safe: a file is changed only if every old text is found exactly once; a file that already has the change is skipped.
# Backups are kept next to each file as <name>.bak_piece40.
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
    shutil.copy(path, path + ".bak_piece40")
    open(path, "w").write(s)
    print(path, ": patched (", len(edits), "changes, backup", path + ".bak_piece40)")

patch('hal/hal.h', [
 (r'''#include <cstdint>
#include "mag_sample.h"
''',
  r'''#include <cstdint>
#include "gps_sample.h"
#include "mag_sample.h"
'''),
 (r'''    virtual MagSample  read_mag() { return MagSample{}; }
};
''',
  r'''    virtual MagSample  read_mag() { return MagSample{}; }
    // Newest GPS fix. A HAL without a GPS returns the default: valid = false.
    virtual GpsSample  read_gps() { return GpsSample{}; }
};
'''),
], done_mark='// Newest GPS fix. A HAL without a GPS returns the default: valid = false.')

patch('hal/hal_sim.h', [
 (r'''#include "mag_model.h"
#include "run_setup.h"
''',
  r'''#include "mag_model.h"
#include "gps_model.h"
#include "run_setup.h"
'''),
 (r'''    MagSample  read_mag() override { return mag_sample_; }
    void      write_motors(const MotorCommand& m) override { cmd_ = m; }
''',
  r'''    MagSample  read_mag() override { return mag_sample_; }
    GpsSample  read_gps() override { return gps_sample_; }
    // Fit a simulated GPS receiver (off until asked: older tests have none).
    void enable_gps(const GpsParams& p, double rate_hz, uint64_t seed) { gps_.emplace(p, rate_hz, seed); }
    void disable_gps() { gps_.reset();  gps_sample_ = GpsSample{}; }       // the receiver dies: no more fixes
    void      write_motors(const MotorCommand& m) override { cmd_ = m; }
'''),
 (r'''    MagSample    mag_sample_;
};
''',
  r'''    MagSample    mag_sample_;
    std::optional<GpsModel> gps_;       // only after enable_gps()
    GpsSample    gps_sample_;
};
'''),
], done_mark='void disable_gps() { gps_.reset();  gps_sample_ = GpsSample{}; }       // the receiver dies: no more fixes')

patch('hal/hal_sim.cpp', [
 (r'''    if (mag_ && mag_->update(t_us_, sim_.s.q)) mag_sample_ = mag_->sample();
}
''',
  r'''    if (mag_ && mag_->update(t_us_, sim_.s.q)) mag_sample_ = mag_->sample();
    // GPS: needs the TRUE position and speed (north, east, down from the start point); new fixes only at the receiver rate
    if (gps_ && gps_->update(t_us_, sim_.s.pos, sim_.s.vel)) gps_sample_ = gps_->sample();
}
'''),
], done_mark='// GPS: needs the TRUE position and speed (north, east, down from the start point); new fixes only at the receiver rate')

patch('vehicle/quad/est.h', [
 (r'''    void  set_attitude(Quat q) { q_ = q; started_ = true; }   // start from a chosen attitude (used in tests)
private:
''',
  r'''    void  set_attitude(Quat q) { q_ = q; started_ = true; }   // start from a chosen attitude (used in tests)
    // Turn the estimate by a small rotation vector in WORLD axes (what the GPS-based tilt fix asks for).
    // learn: fraction of that turn also taken as a gyro offset, so the same turn is not needed again next second.
    void  rotate_world(Vec3 rotvec, double learn);
private:
'''),
], done_mark='// learn: fraction of that turn also taken as a gyro offset, so the same turn is not needed again next second.')

patch('vehicle/quad/est.cpp', [
 (r'''    q_ = normalized(q_ * from_rotvec(w * dt));
}
''',
  r'''    q_ = normalized(q_ * from_rotvec(w * dt));
}

void AttitudeEstimator::rotate_world(Vec3 rv, double learn) {
    if (!started_) return;
    q_ = normalized(from_rotvec(rv) * q_);                     // a turn about world axes goes on the LEFT
    bias_ = bias_ - learn * rotate_inverse(q_, rv);            // a gyro that keeps needing the same turn has an offset
}
'''),
], done_mark='bias_ = bias_ - learn * rotate_inverse(q_, rv);            // a gyro that keeps needing the same turn has an offset')

patch('vehicle/quad/flight.h', [
 (r'''#include "hal.h"
#include "mixer.h"
#include "rate.h"
''',
  r'''#include "hal.h"
#include "mag_heading.h"
#include "mixer.h"
#include "nav_est.h"
#include "pos_ctrl.h"
#include "rate.h"
'''),
 (r'''    HeightParams    height;                 // the height-holding loops
    bool            start_armed = true;     // older code and the tests expect the motors live from the start.
''',
  r'''    HeightParams    height;                 // the height-holding loops
    NavEstParams    nav;                    // position and speed from the GPS (piece 40)
    MagMount        mag_mount;              // how the compass chip sits on the drone, and its calibration (vehicle.cfg)
    double          yaw_gain = 0.5;         // 1/s: how hard the compass pulls the heading estimate (0 = ignore the compass)
    PosParams       pos;                    // holding a spot / flying to one
    bool            start_armed = true;     // older code and the tests expect the motors live from the start.
'''),
 (r'''        : p_(p), est_(p.est), att_(p.att), rate_(p.rate), throttle_(p.hover_throttle),
          hgt_(p.height_est), height_(p.height), armed_(p.start_armed) { height_.reset(p.hover_throttle); }

''',
  r'''        : p_(p), est_(p.est), att_(p.att), rate_(p.rate), throttle_(p.hover_throttle),
          hgt_(p.height_est), height_(p.height), nav_(p.nav), mag_(p.mag_mount), pos_ctrl_(p.pos), armed_(p.start_armed) { height_.reset(p.hover_throttle); }

'''),
 (r'''        throttle_ = throttle;  q_target_ = from_euler(roll, pitch, yaw);  attitude_mode_ = true;
    }
''',
  r'''        throttle_ = throttle;  q_target_ = from_euler(roll, pitch, yaw);  attitude_mode_ = true;
        roll_cmd_ = roll;  pitch_cmd_ = pitch;  yaw_cmd_ = yaw;
    }
'''),
 (r'''    void arm()    { armed_ = true;  height_.reset(p_.hover_throttle); }
    void disarm() { armed_ = false;  mode_ = Mode::Stick; }
    bool armed() const { return armed_; }

    void takeoff_to(double height_m) { arm();  target_m_ = height_m;  mode_ = Mode::TakingOff; }
    void land()                      { mode_ = Mode::Landing;  landed_still_s_ = 0; }
    void hold_height(double height_m) { target_m_ = height_m;  mode_ = Mode::Hold; }
    void fly_by_stick()              { mode_ = Mode::Stick; }

''',
  r'''    void arm()    { armed_ = true;  height_.reset(p_.hover_throttle); }
    void disarm() { armed_ = false;  mode_ = Mode::Stick;  pos_mode_ = PosMode::Off;  auto_hold_ = false; }
    bool armed() const { return armed_; }

    void takeoff_to(double height_m) { arm();  target_m_ = height_m;  mode_ = Mode::TakingOff;  auto_hold_ = true; }   // and stay over the spot, as soon as the GPS is up
    void land()                      { mode_ = Mode::Landing;  landed_still_s_ = 0; }
    void hold_height(double height_m) { target_m_ = height_m;  mode_ = Mode::Hold; }
    void fly_by_stick()              { mode_ = Mode::Stick; }

    // ---- position (piece 40): needs a GPS. Without one these return false and the drone just stays level. ----
    // While a position mode is on, the drone chooses its own roll and pitch; the caller still chooses the yaw.
    enum class PosMode { Off, Hold, GoTo };
    bool hold_position() {                                   // stay where we are
        if (!nav_.ready()) return false;
        pos_n_ = nav_.north_m();  pos_e_ = nav_.east_m();  pos_mode_ = PosMode::Hold;  pos_ctrl_.reset();  auto_hold_ = false;  return true;
    }
    bool go_to(double north_m, double east_m) {              // fly to a spot (metres north / east of the first GPS fix)
        if (!nav_.ready()) return false;
        pos_n_ = north_m;  pos_e_ = east_m;  pos_mode_ = PosMode::GoTo;  pos_ctrl_.reset();  auto_hold_ = false;  return true;
    }
    void free_position() { pos_mode_ = PosMode::Off;  auto_hold_ = false; }
    PosMode pos_mode() const { return pos_mode_; }
    bool   pos_active() const { return pos_mode_ != PosMode::Off && nav_.healthy(); }    // the drone is really flying by GPS right now
    bool   gps_ok() const { return nav_.healthy(); }
    double target_north() const { return pos_n_; }
    double target_east() const { return pos_e_; }
    const NavEstimator& nav() const { return nav_; }
    double dist_to_target() const { return std::hypot(pos_n_ - nav_.north_m(), pos_e_ - nav_.east_m()); }

'''),
 (r'''    const Params& params() const { return p_; }
    void set_params(const Params& p) { p_ = p;  rate_.set_params(p.rate);  att_.set_params(p.att);  height_.set_params(p.height); }
private:
''',
  r'''    const Params& params() const { return p_; }
    void set_params(const Params& p) { p_ = p;  rate_.set_params(p.rate);  att_.set_params(p.att);  height_.set_params(p.height);  nav_.set_params(p.nav);  pos_ctrl_.set_params(p.pos); }
private:
'''),
 (r'''    HeightController   height_;
    Mode               mode_ = Mode::Stick;
''',
  r'''    HeightController   height_;
    NavEstimator       nav_;
    MagHeading         mag_;
    bool               yaw_synced_ = false;
    uint64_t           last_yaw_us_ = 0;
    PositionController pos_ctrl_;
    PosMode            pos_mode_ = PosMode::Off;
    bool               auto_hold_ = false, pos_was_active_ = false;
    double             pos_n_ = 0, pos_e_ = 0, roll_cmd_ = 0, pitch_cmd_ = 0, yaw_cmd_ = 0;
    Mode               mode_ = Mode::Stick;
'''),
], done_mark='void set_params(const Params& p) { p_ = p;  rate_.set_params(p.rate);  att_.set_params(p.att);  height_.set_params(p.height);  nav_.set_params(p.nav);  pos_ctrl_.set_params(p.pos); }')

patch('vehicle/quad/flight.cpp', [
 (r'''#include <algorithm>
#include <limits>
''',
  r'''#include <algorithm>
#include <cmath>
#include <limits>
'''),
 (r'''    est_.update(imu);
    hgt_.predict(imu, est_.attitude());               // how high are we and how fast are we going up
''',
  r'''    est_.update(imu);
    // Compass: the gyro alone cannot know which way is north, and a heading that slowly turns would turn the whole
    // map under the position loops. The first reading sets the heading; later ones pull it gently.
    mag_.update(hal.read_mag());
    if (mag_.ready() && est_.ready() && imu.valid && p_.yaw_gain > 0) {
        const double dtm = last_yaw_us_ && imu.t_us > last_yaw_us_ ? (imu.t_us - last_yaw_us_) * 1e-6 : 0;
        last_yaw_us_ = imu.t_us;
        const Euler e = to_euler(est_.attitude());
        double err = mag_.heading_rad(e.roll, e.pitch) - e.yaw;
        err = std::remainder(err, 2 * M_PI);                                   // the short way round
        if (!yaw_synced_) { est_.rotate_world(Vec3{0, 0, err}, 0);  yaw_synced_ = true; }
        else if (dtm > 0 && dtm < 0.1) est_.rotate_world(Vec3{0, 0, p_.yaw_gain * err * dtm}, p_.nav.gyro_learn);
    }
    // GPS: position and speed, and a check of the tilt against them (the accelerometer alone cannot see a slow lean)
    nav_.correct(hal.read_gps());
    const Vec3 tilt_fix = nav_.predict(imu, est_.attitude());
    est_.rotate_world(tilt_fix, p_.nav.gyro_learn);
    hgt_.predict(imu, est_.attitude());               // how high are we and how fast are we going up
'''),
 (r'''                landed_still_s_ = (hgt_.climb_mps() > -0.12) ? landed_still_s_ + dt : 0;
                if (landed_still_s_ > 0.7) { mode_ = Mode::Landed;  armed_ = false; }
            }
''',
  r'''                landed_still_s_ = (hgt_.climb_mps() > -0.12) ? landed_still_s_ + dt : 0;
                if (landed_still_s_ > 0.7) { mode_ = Mode::Landed;  armed_ = false;  pos_mode_ = PosMode::Off;  auto_hold_ = false; }
            }
'''),
 (r'''        }

''',
  r'''        }

        // Position: when asked, the roll and pitch come from the position loops (the yaw is still the caller's)
        if (auto_hold_ && nav_.ready() && nav_.healthy()) hold_position();       // first chance after take-off: stay over this spot
        bool pos_now = pos_mode_ != PosMode::Off && nav_.healthy() && est_.ready() && dt > 0;
        if (pos_now) {
            if (!pos_was_active_) {                                  // the GPS has just come back: stay where we are now
                pos_ctrl_.reset();
                if (pos_mode_ == PosMode::Hold) { pos_n_ = nav_.north_m();  pos_e_ = nav_.east_m(); }
            }
            double an, ae;
            pos_ctrl_.update(nav_.north_m(), nav_.east_m(), nav_.vel_n(), nav_.vel_e(), pos_n_, pos_e_, dt, an, ae);
            const double yaw = to_euler(est_.attitude()).yaw;
            const double fwd = an * std::cos(yaw) + ae * std::sin(yaw);       // the push, split into nose-forward and to-the-right
            const double rgt = -an * std::sin(yaw) + ae * std::cos(yaw);
            q_target_ = from_euler(std::atan(rgt / 9.80665), -std::atan(fwd / 9.80665), yaw_cmd_);    // nose DOWN = pitch minus = forward
            attitude_mode_ = true;
            if (pos_mode_ == PosMode::GoTo && dist_to_target() < 0.5 && std::hypot(nav_.vel_n(), nav_.vel_e()) < 0.5) pos_mode_ = PosMode::Hold;
        } else if (pos_mode_ != PosMode::Off) {
            pos_ctrl_.reset();
            q_target_ = from_euler(roll_cmd_, pitch_cmd_, yaw_cmd_);          // no GPS: just stay level as told
        }
        pos_was_active_ = pos_now;

'''),
], done_mark='if (pos_mode_ == PosMode::GoTo && dist_to_target() < 0.5 && std::hypot(nav_.vel_n(), nav_.vel_e()) < 0.5) pos_mode_ = PosMode::Hold;')

patch('CMakeLists.txt', [
 (r'''quad_test(test_takeoff hal_sim flight)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
''',
  r'''quad_test(test_takeoff hal_sim flight)
quad_test(test_poshold hal_sim flight)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
'''),
], done_mark='quad_test(test_poshold hal_sim flight)')

patch('link/param_table.h', [
 (r'''        {"LAND_CLIMB",  [](Params& p) { return &p.land_climb;           }, 0.2, 2},
        {"HOVER_THR",   [](Params& p) { return &p.hover_throttle;       }, 0.05, 0.95},
''',
  r'''        {"LAND_CLIMB",  [](Params& p) { return &p.land_climb;           }, 0.2, 2},
        {"HOR_P",       [](Params& p) { return &p.pos.pos_p;            }, 0.1, 3},
        {"SPD_MAX",     [](Params& p) { return &p.pos.speed_max;        }, 0.5, 15},
        {"VEL_P",       [](Params& p) { return &p.pos.vel_p;            }, 0.2, 6},
        {"VEL_I",       [](Params& p) { return &p.pos.vel_i;            }, 0, 2},
        {"TILT_MAX",    [](Params& p) { return &p.pos.tilt_max;         }, 0.1, 0.6},
        {"HOVER_THR",   [](Params& p) { return &p.hover_throttle;       }, 0.05, 0.95},
'''),
], done_mark='{"TILT_MAX",    [](Params& p) { return &p.pos.tilt_max;         }, 0.1, 0.6},')

patch('link/mav_vehicle.h', [
 (r'''    long sent_ = 0, received_ = 0, bad_ = 0;
    uint64_t next_hb_ = 0, next_sys_ = 0, next_att_ = 0, next_pos_ = 0;
    int  param_next_ = -1;                               // -1 = not sending the list; else the index to send next
    bool have_prev_ = false, prev_armed_ = false;
    int  prev_mode_ = -1;
    struct Pending { int severity; std::string text; };
''',
  r'''    long sent_ = 0, received_ = 0, bad_ = 0;
    uint64_t next_hb_ = 0, next_sys_ = 0, next_att_ = 0, next_pos_ = 0, next_home_ = 0, next_tgt_ = 0;
    bool prev_gps_ok_ = false, had_gps_ = false;
    int  param_next_ = -1;                               // -1 = not sending the list; else the index to send next
    bool have_prev_ = false, prev_armed_ = false;
    int  prev_mode_ = -1, prev_pmode_ = 0;
    struct Pending { int severity; std::string text; };
'''),
], done_mark='uint64_t next_hb_ = 0, next_sys_ = 0, next_att_ = 0, next_pos_ = 0, next_home_ = 0, next_tgt_ = 0;')

patch('link/mav_vehicle.cpp', [
 (r'''#include "mavlink.h"            // third_party/mavlink/common/mavlink.h (MIT licence)
#include "param_table.h"
''',
  r'''#include "mavlink.h"            // third_party/mavlink/common/mavlink.h (MIT licence)
#include "geo.h"
#include "param_table.h"
'''),
 (r'''const uint64_t HB_US = 1000000, SYS_US = 500000, ATT_US = 100000, POS_US = 200000;       // 1, 2, 10, 5 per second

''',
  r'''const uint64_t HB_US = 1000000, SYS_US = 500000, ATT_US = 100000, POS_US = 200000;       // 1, 2, 10, 5 per second
const uint64_t HOME_US = 5000000, TGT_US = 500000;                                       // 0.2 and 2 per second

// Heartbeat "custom mode": the height mode in the low byte, the position mode (0 off, 1 hold, 2 going) in the next.
uint32_t custom_mode(const Flight& f) { return (uint32_t)f.mode() | ((uint32_t)f.pos_mode() << 8); }

'''),
 (r'''    }
    have_prev_ = true;  prev_armed_ = armed;  prev_mode_ = mode;
''',
  r'''    }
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
    have_prev_ = true;  prev_armed_ = armed;  prev_mode_ = mode;
'''),
 (r'''        mavlink_msg_heartbeat_pack_chan(sys, COMP, CHAN, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, base,
                                        (uint32_t)mode, armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
        out(m);
''',
  r'''        mavlink_msg_heartbeat_pack_chan(sys, COMP, CHAN, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, base,
                                        custom_mode(flight), armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
        out(m);
'''),
 (r'''        double hdg = e.yaw * 180.0 / M_PI;  if (hdg < 0) hdg += 360.0;
        mavlink_msg_global_position_int_pack_chan(sys, COMP, CHAN, &m, ms,
            (int32_t)std::lround(x.lat_deg * 1e7), (int32_t)std::lround(x.lon_deg * 1e7), (int32_t)std::lround(x.alt_msl_m * 1000),
            (int32_t)std::lround(flight.height_m() * 1000),
            (int16_t)std::lround(x.vel_ned.x * 100), (int16_t)std::lround(x.vel_ned.y * 100), (int16_t)std::lround(-flight.climb_mps() * 100),
            (uint16_t)std::lround(hdg * 100));
        out(m);
''',
  r'''        double hdg = e.yaw * 180.0 / M_PI;  if (hdg < 0) hdg += 360.0;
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
'''),
 (r'''        next_sys_ = now + SYS_US;
        const uint32_t sensors = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
        const bool baro_ok = flight.height_estimator().ready();
        const uint32_t health = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | (baro_ok ? (uint32_t)MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE : 0u);
        mavlink_msg_sys_status_pack_chan(sys, COMP, CHAN, &m, sensors, sensors, health, 0,
''',
  r'''        next_sys_ = now + SYS_US;
        const uint32_t sensors = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE | MAV_SYS_STATUS_SENSOR_GPS;
        const bool baro_ok = flight.height_estimator().ready();
        const uint32_t health = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | (baro_ok ? (uint32_t)MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE : 0u) | (flight.gps_ok() ? (uint32_t)MAV_SYS_STATUS_SENSOR_GPS : 0u);
        mavlink_msg_sys_status_pack_chan(sys, COMP, CHAN, &m, sensors, sensors, health, 0,
'''),
 (r'''            else { flight.land();  result = MAV_RESULT_ACCEPTED; }
        } else if (c.command == MAV_CMD_PREFLIGHT_STORAGE) {
''',
  r'''            else { flight.land();  result = MAV_RESULT_ACCEPTED; }
        } else if (c.command == MAV_CMD_NAV_LOITER_UNLIM) {                   // "stay where you are"
            if (!flight.armed()) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Hold refused: not armed"); }
            else if (flight.hold_position()) result = MAV_RESULT_ACCEPTED;
            else { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Hold refused: no GPS position yet"); }
        } else if (c.command == MAV_CMD_PREFLIGHT_STORAGE) {
'''),
 (r'''            } else result = MAV_RESULT_ACCEPTED;
        }
''',
  r'''            } else result = MAV_RESULT_ACCEPTED;
        }
        mavlink_msg_command_ack_pack_chan(sys, COMP, CHAN, &m, c.command, result, 0, 0, in.sysid, in.compid);
        out(m);
        break; }
    case MAVLINK_MSG_ID_COMMAND_INT: {                      // "fly to this latitude and longitude" arrives this way
        mavlink_command_int_t c;  mavlink_msg_command_int_decode(&in, &c);
        if (!mine(c.target_system, c.target_component)) return;
        uint8_t result = MAV_RESULT_UNSUPPORTED;
        if (c.command == MAV_CMD_DO_REPOSITION) {
            const double lat = c.x * 1e-7, lon = c.y * 1e-7;
            double n = 0, e = 0;
            if (!flight.armed()) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: not armed"); }
            else if (!flight.nav().ready()) { result = MAV_RESULT_TEMPORARILY_REJECTED;  say(MAV_SEVERITY_WARNING, "Go-to refused: no GPS position yet"); }
            else if (!(std::fabs(lat) <= 90 && std::fabs(lon) <= 180)) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: bad position"); }
            else {
                flight.nav().to_local(lat, lon, n, e);
                if (std::hypot(n, e) > 2000) { result = MAV_RESULT_DENIED;  say(MAV_SEVERITY_WARNING, "Go-to refused: over 2 km from home"); }
                else if (flight.go_to(n, e)) {
                    result = MAV_RESULT_ACCEPTED;
                    if (c.z >= 0.5f && c.z <= 100.0f && flight.mode() == Flight::Mode::Hold) flight.hold_height(c.z);   // NaN fails both tests: keep the height
                } else result = MAV_RESULT_TEMPORARILY_REJECTED;
            }
        }
'''),
], done_mark='const uint32_t health = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | (baro_ok ? (uint32_t)MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE : 0u) | (flight.gps_ok() ? (uint32_t)MAV_SYS_STATUS_SENSOR_GPS : 0u);')

patch('link/mav_gcs.h', [
 (r'''    float    volts = 0, amps = 0;  int remaining_pct = -1;
    bool     baro_ok = false;
    long     n_heartbeat = 0, n_attitude = 0, n_position = 0, n_sys = 0;
''',
  r'''    float    volts = 0, amps = 0;  int remaining_pct = -1;
    bool     baro_ok = false, gps_ok = false;
    bool     have_home = false;  double home_lat_deg = 0, home_lon_deg = 0, home_alt_m = 0;     // (0, 0) of the drone's map
    bool     have_target = false; double target_lat_deg = 0, target_lon_deg = 0;             // where it is trying to go
    long     n_heartbeat = 0, n_attitude = 0, n_position = 0, n_sys = 0;
'''),
 (r'''    void takeoff(float height_m);   void land();
    void request_params();                               // ask for the whole list; they arrive one at a time
''',
  r'''    void takeoff(float height_m);   void land();
    void hold_position();                                // stay where you are
    void go_to(double lat_deg, double lon_deg, float height_m = -1);     // fly to a spot; height < 0 = keep the height
    void request_params();                               // ask for the whole list; they arrive one at a time
'''),
 (r'''    std::deque<std::string>& log() { return log_; }      // newest text last
    static const char* mode_name(uint32_t custom_mode);
    long bad_packets() const { return bad_; }
''',
  r'''    std::deque<std::string>& log() { return log_; }      // newest text last
    static const char* mode_name(uint32_t custom_mode);          // height part: "hold height", ...
    static const char* pos_name(uint32_t custom_mode);           // position part: "holding position", ...
    long bad_packets() const { return bad_; }
'''),
], done_mark="bool     have_home = false;  double home_lat_deg = 0, home_lon_deg = 0, home_alt_m = 0;     // (0, 0) of the drone's map")

patch('link/mav_gcs.cpp', [
 (r'''    static const char* N[] = {"stick", "hold height", "taking off", "landing", "landed"};
    return m < 5 ? N[m] : "?";
}
''',
  r'''    static const char* N[] = {"stick", "hold height", "taking off", "landing", "landed"};
    m &= 0xFF;
    return m < 5 ? N[m] : "?";
}
const char* GcsLink::pos_name(uint32_t m) {
    static const char* N[] = {"free", "holding position", "going to a spot"};
    m = (m >> 8) & 0xFF;
    return m < 3 ? N[m] : "?";
}
'''),
 (r'''void GcsLink::save_params()          { command(MAV_CMD_PREFLIGHT_STORAGE, 1); }
void GcsLink::request_params() {
''',
  r'''void GcsLink::save_params()          { command(MAV_CMD_PREFLIGHT_STORAGE, 1); }
void GcsLink::hold_position()        { command(MAV_CMD_NAV_LOITER_UNLIM); }
void GcsLink::go_to(double lat, double lon, float h) {
    mavlink_message_t m;
    mavlink_msg_command_int_pack_chan(MY_SYS, MY_COMP, CHAN, &m, (uint8_t)(st_.sysid ? st_.sysid : 1), MAV_COMP_ID_AUTOPILOT1,
                                      MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, MAV_CMD_DO_REPOSITION, 0, 0, -1, 0, 0, NAN,
                                      (int32_t)std::lround(lat * 1e7), (int32_t)std::lround(lon * 1e7), h >= 0 ? h : NAN);
    send_msg(&m);
}
void GcsLink::request_params() {
'''),
 (r'''                st_.baro_ok = (s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE) != 0;
                ++st_.n_sys;  break; }
            case MAVLINK_MSG_ID_COMMAND_ACK: {
''',
  r'''                st_.baro_ok = (s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE) != 0;
                st_.gps_ok = (s.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_GPS) != 0;
                ++st_.n_sys;  break; }
            case MAVLINK_MSG_ID_HOME_POSITION: {
                mavlink_home_position_t h;  mavlink_msg_home_position_decode(&m, &h);
                st_.have_home = true;  st_.home_lat_deg = h.latitude * 1e-7;  st_.home_lon_deg = h.longitude * 1e-7;  st_.home_alt_m = h.altitude * 1e-3;  break; }
            case MAVLINK_MSG_ID_POSITION_TARGET_GLOBAL_INT: {
                mavlink_position_target_global_int_t t;  mavlink_msg_position_target_global_int_decode(&m, &t);
                st_.have_target = true;  st_.target_lat_deg = t.lat_int * 1e-7;  st_.target_lon_deg = t.lon_int * 1e-7;  break; }
            case MAVLINK_MSG_ID_COMMAND_ACK: {
'''),
], done_mark='st_.have_home = true;  st_.home_lat_deg = h.latitude * 1e-7;  st_.home_lon_deg = h.longitude * 1e-7;  st_.home_alt_m = h.altitude * 1e-3;  break; }')

patch('gcs/gcs.cpp', [
 (r'''#include <vector>
#include "mav_gcs.h"
''',
  r'''#include <vector>
#include "geo.h"
#include "mav_gcs.h"
'''),
 (r'''const char* command_words(int c) {
    switch (c) { case 400: return "arm / disarm";  case 22: return "take off";  case 21: return "land";  case 245: return "save numbers"; }
    return "command";
}

struct History {                                  // the last minute, for the graphs
    std::vector<float> t, roll, pitch, alt, climb;
    void add(float now, const VehicleState& s) {
        t.push_back(now);  roll.push_back(s.roll * 180 / PI_F);  pitch.push_back(s.pitch * 180 / PI_F);
        alt.push_back(s.rel_alt_m);  climb.push_back(-s.vd);
        while (t.size() > 1 && now - t.front() > 60) { t.erase(t.begin());  roll.erase(roll.begin());  pitch.erase(pitch.begin());  alt.erase(alt.begin());  climb.erase(climb.begin()); }
    }
''',
  r'''const char* command_words(int c) {
    switch (c) { case 400: return "arm / disarm";  case 22: return "take off";  case 21: return "land";  case 245: return "save numbers";  case 17: return "hold position";  case 192: return "fly to a spot"; }
    return "command";
}

// metres north and east of the drone's own (0, 0), from a latitude and longitude
void to_map(const VehicleState& s, double lat, double lon, double& north, double& east) {
    geo::Origin o;  o.lat_deg = s.home_lat_deg;  o.lon_deg = s.home_lon_deg;  o.alt_m = s.home_alt_m;
    const Vec3 v = geo::to_local(lat, lon, o.alt_m, o);  north = v.x;  east = v.y;
}

struct History {                                  // the last minute, for the graphs and the map
    std::vector<float> t, roll, pitch, alt, climb, pn, pe;
    void add(float now, const VehicleState& s) {
        double n = 0, e = 0;  if (s.have_home) to_map(s, s.lat_deg, s.lon_deg, n, e);
        t.push_back(now);  roll.push_back(s.roll * 180 / PI_F);  pitch.push_back(s.pitch * 180 / PI_F);
        alt.push_back(s.rel_alt_m);  climb.push_back(-s.vd);  pn.push_back((float)n);  pe.push_back((float)e);
        while (t.size() > 1 && now - t.front() > 60) { t.erase(t.begin());  roll.erase(roll.begin());  pitch.erase(pitch.begin());  alt.erase(alt.begin());  climb.erase(climb.begin());  pn.erase(pn.begin());  pe.erase(pe.begin()); }
    }
'''),
 (r'''    glfwWindowHint(GLFW_SAMPLES, 4);
    GLFWwindow* win = glfwCreateWindow(1280, 800, "drone ground station", nullptr, nullptr);
    if (!win) { std::fprintf(stderr, "cannot open window\n");  glfwTerminate();  return 1; }
''',
  r'''    glfwWindowHint(GLFW_SAMPLES, 4);
    GLFWwindow* win = glfwCreateWindow(1600, 900, "drone ground station", nullptr, nullptr);
    if (!win) { std::fprintf(stderr, "cannot open window\n");  glfwTerminate();  return 1; }
'''),
 (r'''    History hist;  double last_hist = 0, params_asked_at = -100;  bool was_ok = false;
    float takeoff_h = 5.0f;  bool force = false;
    std::vector<std::string> shown_log;
''',
  r'''    History hist;  double last_hist = 0, params_asked_at = -100;  bool was_ok = false;
    float takeoff_h = 5.0f;  bool force = false;  float goto_n = 20.0f, goto_e = 0.0f;
    std::vector<std::string> shown_log;
'''),
 (r'''                ImGui::SameLine(190);  ImGui::TextColored(s.armed ? amber : grey, s.armed ? "ARMED" : "disarmed");
                ImGui::SameLine(300);  ImGui::Text("%s", GcsLink::mode_name(s.custom_mode));
                ImGui::SameLine(470);
                if (s.volts > 0) ImGui::Text("battery %.2f V  %.1f A%s", s.volts, s.amps, s.remaining_pct >= 0 ? ("  " + std::to_string(s.remaining_pct) + " %").c_str() : "");
''',
  r'''                ImGui::SameLine(190);  ImGui::TextColored(s.armed ? amber : grey, s.armed ? "ARMED" : "disarmed");
                ImGui::SameLine(300);  ImGui::Text("%s, %s", GcsLink::mode_name(s.custom_mode), GcsLink::pos_name(s.custom_mode));
                ImGui::SameLine(560);  ImGui::TextColored(s.gps_ok ? green : amber, s.gps_ok ? "GPS ok" : "no GPS");
                ImGui::SameLine(650);
                if (s.volts > 0) ImGui::Text("battery %.2f V  %.1f A%s", s.volts, s.amps, s.remaining_pct >= 0 ? ("  " + std::to_string(s.remaining_pct) + " %").c_str() : "");
'''),
 (r'''        // ---------------- controls ----------------
        ImGui::SetNextWindowPos(ImVec2(610, 78), once);  ImGui::SetNextWindowSize(ImVec2(300, 250), once);
        ImGui::Begin("Controls");
''',
  r'''        // ---------------- controls ----------------
        ImGui::SetNextWindowPos(ImVec2(610, 78), once);  ImGui::SetNextWindowSize(ImVec2(300, 360), once);
        ImGui::Begin("Controls");
'''),
 (r'''            if (ImGui::Button("Land", ImVec2(130, 36))) link.land();
            ImGui::EndDisabled();
''',
  r'''            if (ImGui::Button("Land", ImVec2(130, 36))) link.land();
            if (ImGui::Button("Hold position", ImVec2(270, 30))) link.hold_position();
            ImGui::SetNextItemWidth(130);  ImGui::InputFloat("north m", &goto_n, 1.0f, 10.0f, "%.0f");
            ImGui::SetNextItemWidth(130);  ImGui::InputFloat("east m", &goto_e, 1.0f, 10.0f, "%.0f");
            if (ImGui::Button("Fly to that spot", ImVec2(270, 30)) && s.have_home) {
                // (0, 0) is the drone's own start; the command carries a latitude and longitude, like every MAVLink ground station
                double npd, epd;  geo::metres_per_degree(s.home_lat_deg, npd, epd);
                link.go_to(s.home_lat_deg + goto_n / npd, s.home_lon_deg + goto_e / epd);
            }
            ImGui::EndDisabled();
'''),
 (r'''            else ImGui::TextDisabled("no commands sent yet");
            ImGui::TextDisabled("'force' lets a disarm through even in the air.");
        }
''',
  r'''            else ImGui::TextDisabled("no commands sent yet");
            ImGui::TextDisabled("force: disarm even in the air");
        }
'''),
 (r'''        // ---------------- messages from the drone ----------------
        ImGui::SetNextWindowPos(ImVec2(610, 338), once);  ImGui::SetNextWindowSize(ImVec2(300, 232), once);
        ImGui::Begin("Messages");
''',
  r'''        // ---------------- messages from the drone ----------------
        ImGui::SetNextWindowPos(ImVec2(610, 448), once);  ImGui::SetNextWindowSize(ImVec2(300, 122), once);
        ImGui::Begin("Messages");
'''),
 (r'''
        // ---------------- graphs ----------------
        ImGui::SetNextWindowPos(ImVec2(10, 580), once);  ImGui::SetNextWindowSize(ImVec2(900, 210), once);
        ImGui::Begin("Graphs");
''',
  r'''
        // ---------------- map: the drone from above, north up ----------------
        ImGui::SetNextWindowPos(ImVec2(920, 78), once);  ImGui::SetNextWindowSize(ImVec2(360, 492), once);
        ImGui::Begin("Map");
        {
            double dn = 0, de = 0, tn = 0, te = 0;
            if (s.have_home) to_map(s, s.lat_deg, s.lon_deg, dn, de);
            const bool tgt = s.have_home && s.have_target && s.custom_mode >> 8;
            if (tgt) to_map(s, s.target_lat_deg, s.target_lon_deg, tn, te);
            // zoom so the drone, its start and its target are all in view (never closer than 15 m across)
            double span = 15.0;
            span = std::max({span, std::fabs(dn) * 1.3, std::fabs(de) * 1.3, tgt ? std::fabs(tn) * 1.3 : 0.0, tgt ? std::fabs(te) * 1.3 : 0.0});
            const ImVec2 av = ImGui::GetContentRegionAvail();
            const double asp = av.x / std::max(1.0f, av.y - 40);
            const double xh = asp >= 1 ? span * asp : span, yh = asp >= 1 ? span : span / asp;
            if (ImPlot::BeginPlot("##map", ImVec2(-1, av.y - 24), ImPlotFlags_NoMouseText | ImPlotFlags_NoLegend)) {
                ImPlot::SetupAxes("east m", "north m", ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
                ImPlot::SetupAxisLimits(ImAxis_X1, -xh, xh, ImGuiCond_Always);
                ImPlot::SetupAxisLimits(ImAxis_Y1, -yh, yh, ImGuiCond_Always);
                const double zx = 0, zy = 0;
                if (!hist.t.empty()) ImPlot::PlotLine("track", hist.pe.data(), hist.pn.data(), (int)hist.t.size());
                ImPlot::PlotScatter("start", &zx, &zy, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Square, ImPlotProp_MarkerSize, 8.0f));
                if (tgt) ImPlot::PlotScatter("target", &te, &tn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Cross, ImPlotProp_MarkerSize, 12.0f));
                if (s.have_home) ImPlot::PlotScatter("drone", &de, &dn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Diamond, ImPlotProp_MarkerSize, 10.0f));
                if (ImPlot::IsPlotHovered() && ImGui::IsMouseDoubleClicked(0)) {       // a double click picks the spot to fly to
                    const ImPlotPoint m = ImPlot::GetPlotMousePos();
                    goto_e = (float)std::round(m.x);  goto_n = (float)std::round(m.y);
                }
                ImPlot::EndPlot();
            }
            ImGui::TextDisabled("double-click the map to pick a spot");
        }
        ImGui::End();

        // ---------------- graphs ----------------
        ImGui::SetNextWindowPos(ImVec2(10, 580), once);  ImGui::SetNextWindowSize(ImVec2(1270, 310), once);
        ImGui::Begin("Graphs");
'''),
 (r'''        // ---------------- parameters ----------------
        ImGui::SetNextWindowPos(ImVec2(920, 78), once);  ImGui::SetNextWindowSize(ImVec2(350, 712), once);
        ImGui::Begin("Parameters");
''',
  r'''        // ---------------- parameters ----------------
        ImGui::SetNextWindowPos(ImVec2(1290, 78), once);  ImGui::SetNextWindowSize(ImVec2(300, 812), once);
        ImGui::Begin("Parameters");
'''),
 (r'''            ImGui::TextDisabled("%zu of %d.  Type a number, press Enter.", link.params().size(), link.params_expected());
            ImGui::TextDisabled("The drone answers with the value it now uses.");
            ImGui::Separator();
''',
  r'''            ImGui::TextDisabled("%zu of %d.  Type a number, press Enter.", link.params().size(), link.params_expected());
            ImGui::TextDisabled("It answers with the value in use.");
            ImGui::Separator();
'''),
], done_mark='while (t.size() > 1 && now - t.front() > 60) { t.erase(t.begin());  roll.erase(roll.begin());  pitch.erase(pitch.begin());  alt.erase(alt.begin());  climb.erase(climb.begin());  pn.erase(pn.begin());  pe.erase(pe.begin()); }')

patch('tools/sitl.cpp', [
 (r'''//   ./build/sitl --speed 4             four times faster than real time (for tests)
//   ./build/sitl --noisy               fly with the IMU numbers of sim_sensors.cfg instead of a perfect IMU (see the note below)
//   ./build/sitl --to 127.0.0.1:14550 --listen 14540
''',
  r'''//   ./build/sitl --speed 4             four times faster than real time (for tests)
//   ./build/sitl --perfect             fly with a perfect IMU instead of the noisy one of sim_sensors.cfg
//   ./build/sitl --to 127.0.0.1:14550 --listen 14540
'''),
 (r'''int main(int argc, char** argv) {
    bool noisy = false;  double seconds = 1e18, speed = 1.0;  int listen_port = 14540, to_port = 14550;  std::string to_host = "127.0.0.1";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--seconds" && i + 1 < argc) seconds = std::atof(argv[++i]);
        else if (a == "--noisy") noisy = true;
        else if (a == "--speed" && i + 1 < argc) speed = std::atof(argv[++i]);
''',
  r'''int main(int argc, char** argv) {
    bool perfect = false;  double seconds = 1e18, speed = 1.0;  int listen_port = 14540, to_port = 14550;  std::string to_host = "127.0.0.1";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--seconds" && i + 1 < argc) seconds = std::atof(argv[++i]);
        else if (a == "--perfect") perfect = true;
        else if (a == "--speed" && i + 1 < argc) speed = std::atof(argv[++i]);
'''),
 (r'''    RunSetup rs = RunSetup::from_cfgs(cfg, sim_cfg);
    // Like the viewer, fly with a perfect IMU unless asked. Reason: the flight code has no way yet to notice a slowly
    // leaning drone (its gyro-only estimator believes its own gyro, and a biased gyro leans it over). With the noisy
    // IMU of sim_sensors.cfg the drone tips over after about half a minute of hover. Fixing that needs the GPS
    // velocity in the estimator: the position-hold piece.
    if (!noisy) rs.sensors = SensorParams{};
    Params fp;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;
''',
  r'''    RunSetup rs = RunSetup::from_cfgs(cfg, sim_cfg);
    // The IMU is noisy and biased, as sim_sensors.cfg says (--perfect switches that off). Since piece 40 the drone no longer
    // leans over by itself: once the GPS has a fix, its speed and the compass keep the attitude honest. Before the fix
    // (5 s in the simulator) it flies on its gyro alone, which is fine for a few seconds.
    if (perfect) rs.sensors = SensorParams{};
    Params fp;  fp.mag_mount = rs.mag_mount;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;
'''),
 (r'''    HalSim hal(qp, rs);
    hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};      // resting on its feet
''',
  r'''    HalSim hal(qp, rs);
    hal.enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);
    hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};      // resting on its feet
'''),
], done_mark='bool perfect = false;  double seconds = 1e18, speed = 1.0;  int listen_port = 14540, to_port = 14550;  std::string to_host = "127.0.0.1";')

patch('tests/test_mavlink.cpp', [
 (r'''    HalSim hal;  Flight flight;  MemWire wire;  MavVehicle veh;  GcsLink gcs;
    static Params make_params(const QuadParams& qp, const Cfg& cfg) {
        Params fp;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
        fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;  fp.start_armed = false;
        return fp;
    }
    Rig(const Cfg& cfg, const Cfg& sim_cfg, const std::string& params_path = "")
        : qp(QuadParams::from_cfg(cfg)), rs(RunSetup::from_cfgs(cfg, sim_cfg)), hal(qp, rs),
          flight(make_params(qp, cfg)), veh(wire.a, 1, params_path), gcs(wire.b) {
        home.lat_deg = sim_cfg.num("gps.origin_lat_deg");  home.lon_deg = sim_cfg.num("gps.origin_lon_deg");  home.alt_m = sim_cfg.num("gps.origin_alt_m");
        hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
        hal.sim().set_motor_speed_to(0);
    }
''',
  r'''    HalSim hal;  Flight flight;  MemWire wire;  MavVehicle veh;  GcsLink gcs;
    static Params make_params(const QuadParams& qp, const Cfg& cfg, const RunSetup& rs) {
        Params fp;  fp.mag_mount = rs.mag_mount;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
        fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;  fp.start_armed = false;
        return fp;
    }
    Rig(const Cfg& cfg, const Cfg& sim_cfg, const std::string& params_path = "", bool gps = false)
        : qp(QuadParams::from_cfg(cfg)), rs(RunSetup::from_cfgs(cfg, sim_cfg)), hal(qp, rs),
          flight(make_params(qp, cfg, rs)), veh(wire.a, 1, params_path), gcs(wire.b) {
        home.lat_deg = sim_cfg.num("gps.origin_lat_deg");  home.lon_deg = sim_cfg.num("gps.origin_lon_deg");  home.alt_m = sim_cfg.num("gps.origin_alt_m");
        hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
        hal.sim().set_motor_speed_to(0);
        if (gps) hal.enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);
    }
'''),
 (r'''    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
''',
  r'''    }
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
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
'''),
], done_mark='CHECK(s.have_home && std::fabs(s.home_lat_deg - r.home.lat_deg) < 2e-5 && std::fabs(s.home_lon_deg - r.home.lon_deg) < 2e-5, "it tells where (0, 0) of its map is on earth (within 2 m of the config\'s start)");')

patch('viewer/flight_viewer.cpp', [
 (r'''    RunSetup rs = RunSetup::from_cfgs(cfg, sim_cfg);
    SensorParams imu_cfg = rs.sensors;              // the IMU numbers of your files: used only while the menu line IMU / IN FLIGHT is ON
''',
  r'''    RunSetup rs = RunSetup::from_cfgs(cfg, sim_cfg);
    fp.mag_mount = rs.mag_mount;                    // compass: the same mount and calibration the flight code reads from vehicle.cfg
    SensorParams imu_cfg = rs.sensors;              // the IMU numbers of your files: used only while the menu line IMU / IN FLIGHT is ON
'''),
 (r'''        hal = std::make_unique<HalSim>(qp, rs);
        hal->sim().wind = weather;                  // a restart keeps the weather you set
''',
  r'''        hal = std::make_unique<HalSim>(qp, rs);
        hal->enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);     // a GPS receiver (finds its fix after a few seconds)
        hal->sim().wind = weather;                  // a restart keeps the weather you set
'''),
], done_mark='hal->enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);     // a GPS receiver (finds its fix after a few seconds)')
