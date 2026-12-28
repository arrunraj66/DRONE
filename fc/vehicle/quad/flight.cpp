#include "flight.h"
#include <algorithm>
#include <cmath>
#include <limits>

// Version 3: estimate the attitude; if we were told an angle, the attitude loop turns it into a wanted
// turning rate; the rate controller holds that rate; the mixer turns the pushes into motor commands.
void Flight::step(Hal& hal) {
    ImuSample imu = hal.read_imu();
    // calibration (all zero and one until the ground station has measured something)
    imu.gyro = imu.gyro - p_.gyro_off;
    imu.accel = {(imu.accel.x - p_.acc_off.x) * p_.acc_scale.x, (imu.accel.y - p_.acc_off.y) * p_.acc_scale.y, (imu.accel.z - p_.acc_off.z) * p_.acc_scale.z};
    // Resting: motors off or only idling, and not being turned. (In the air the accelerometer is fooled by thrust.)
    const bool resting = (!armed_ || waiting_) && norm(imu.gyro) < 0.15;
    est_.update(imu, resting);
    imu_ok_ = imu.valid;
    if (imu.valid) imu_us_ = imu.t_us;
    if (imu.valid) gyro_mag_ = std::sqrt(imu.gyro.x * imu.gyro.x + imu.gyro.y * imu.gyro.y + imu.gyro.z * imu.gyro.z);
    // Compass: the gyro alone cannot know which way is north, and a heading that slowly turns would turn the whole
    // map under the position loops. The first reading sets the heading; later ones pull it gently.
    mag_.update(hal.read_mag());
    if (mag_.ready() && est_.ready() && imu.valid && p_.yaw_gain > 0) {
        const double dtm = last_yaw_us_ && imu.t_us > last_yaw_us_ ? (imu.t_us - last_yaw_us_) * 1e-6 : 0;
        last_yaw_us_ = imu.t_us;
        const Euler e = to_euler(est_.attitude());
        double err = mag_.heading_rad(e.roll, e.pitch) - e.yaw;
        err = std::remainder(err, 6.283185307179586);                         // the short way round (2 pi; M_PI is not defined by every compiler)
        if (!yaw_synced_) { est_.rotate_world(Vec3{0, 0, err}, 0);  yaw_synced_ = true;  yaw_err_ = 0; }
        else { yaw_err_ = err;  if (dtm > 0 && dtm < 0.1) est_.rotate_world(Vec3{0, 0, p_.yaw_gain * err * dtm}, p_.nav.gyro_learn); }
    }
    att_step(imu);                                    // typed attitude filter, if there is one (piece 64f)
    // GPS: position and speed, and a check of the tilt against them (the accelerometer alone cannot see a slow lean)
    nav_.correct(hal.read_gps());
    const Vec3 tilt_fix = nav_.predict(imu, attitude());
    est_.rotate_world(tilt_fix, p_.nav.gyro_learn);
    tilt_fix_ = tilt_fix;
    hgt_.predict(imu, attitude());               // how high are we and how fast are we going up
    hgt_.correct(hal.read_baro());
    MotorCommand m;                                   // all zeros = motors stopped
    if (imu.valid && armed_ && waiting_) {                // armed on the ground: just turn the motors slowly
        m.u.fill(p_.motor_min);  have_last_ = false;
    } else if (imu.valid && armed_) {                                  // only spin the motors if the sensor is alive
        double dt = 0;
        if (have_last_ && imu.t_us > last_us_) dt = (double)(imu.t_us - last_us_) * 1e-6;
        last_us_ = imu.t_us;  have_last_ = true;

        // Failsafe: flying by GPS (a position mode or a mission) and the GPS has been gone too long: come down.
        // The drone has been staying level and holding its height meanwhile, but without a position it cannot go anywhere useful.
        if (p_.gps_fs_s > 0 && (pos_mode_ != PosMode::Off || mission_running_) && !nav_.healthy() && mode_ != Mode::Landing) {
            gps_lost_s_ += dt;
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
        if (rtl_ && !(pos_mode_ == PosMode::GoTo && pos_n_ == rtl_n_ && pos_e_ == rtl_e_)) rtl_ = false;
        if (rtl_ && std::hypot(nav_.north_m() - rtl_n_, nav_.east_m() - rtl_e_) < p_.wp_radius) { rtl_ = false;  land(); }
        fence_step();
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

        // Where does the throttle come from? In Stick mode, from whoever last commanded us. Otherwise the
        // height loops work it out, and the tilt correction keeps the UPWARD part of the thrust steady when
        // the drone is leaning (lean 30 degrees and only cos(30) of the thrust still points up).
        double throttle = throttle_;
        if (mode_ != Mode::Stick && hgt_.ready() && dt > 0) {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            double want_climb = nan;                  // Hold: let the height loop decide
            if (mode_ == Mode::TakingOff) {
                // Taking off is just holding the target with a speed limit on the way up. Easing off as it
                // arrives, instead of climbing flat out until the last moment, is what stops the overshoot.
                want_climb = std::clamp(p_.height.height_p * (target_m_ - hgt_.height_m()),
                                        -p_.height.climb_down_max, p_.takeoff_climb);
                // Arrived. Just change mode: the height loop keeps what it has learned about this drone
                // on the way up, which is worth more than starting again from the guessed hover throttle.
                if (hgt_.height_m() >= target_m_ - 0.15) mode_ = Mode::Hold;
            } else if (mode_ == Mode::Landing) {
                want_climb = -p_.land_climb;
                // It has landed when it stops going down even though we are still asking it to. Wait a
                // moment before believing it, so a gust or a bounce does not look like the ground.
                landed_still_s_ = (hgt_.climb_mps() > -0.12) ? landed_still_s_ + dt : 0;
                if (landed_still_s_ > 0.7) { mode_ = Mode::Landed;  armed_ = false;  pos_mode_ = PosMode::Off;  auto_hold_ = false; }
            }
            throttle = height_.update(hgt_.height_m(), hgt_.climb_mps(), target_m_, dt, want_climb);
            if (est_.ready()) {
                const Euler e = to_euler(attitude());
                throttle /= std::max(0.5, std::cos(e.roll) * std::cos(e.pitch));
            }
            throttle = std::min(throttle, 1.0);
        }

        // Position: when asked, the roll and pitch come from the position loops (the yaw is still the caller's)
        if (mission_running_ && dt > 0) run_mission(dt);
        if (auto_hold_ && nav_.ready() && nav_.healthy()) hold_position();       // first chance after take-off: stay over this spot
        bool pos_now = pos_mode_ != PosMode::Off && nav_.healthy() && est_.ready() && dt > 0;
        if (pos_now) {
            if (!pos_was_active_) {                                  // the GPS has just come back: stay where we are now
                pos_ctrl_.reset();
                if (pos_mode_ == PosMode::Hold) { pos_n_ = nav_.north_m();  pos_e_ = nav_.east_m(); }
            }
            double an, ae;
            PosParams pp = p_.pos;                       // a mission may ask for its own speed
            if (mission_running_ && speed_mission_ > 0) pp.speed_max = speed_mission_;
            pos_ctrl_.set_params(pp);
            pos_ctrl_.update(nav_.north_m(), nav_.east_m(), nav_.vel_n(), nav_.vel_e(), pos_n_, pos_e_, dt, an, ae);
            const double yaw = to_euler(attitude()).yaw;
            const double fwd = an * std::cos(yaw) + ae * std::sin(yaw);       // the push, split into nose-forward and to-the-right
            const double rgt = -an * std::sin(yaw) + ae * std::cos(yaw);
            q_target_ = from_euler(std::atan(rgt / 9.80665), -std::atan(fwd / 9.80665), yaw_fixed_ ? yaw_mission_ : yaw_cmd_);    // nose DOWN = pitch minus = forward
            attitude_mode_ = true;
            if (pos_mode_ == PosMode::GoTo && dist_to_target() < 0.5 && std::hypot(nav_.vel_n(), nav_.vel_e()) < 0.5) pos_mode_ = PosMode::Hold;
        } else if (pos_mode_ != PosMode::Off) {
            pos_ctrl_.reset();
            q_target_ = from_euler(roll_cmd_, pitch_cmd_, yaw_fixed_ ? yaw_mission_ : yaw_cmd_);          // no GPS: just stay level as told
        }
        pos_was_active_ = pos_now;

        Vec3 want_rate = target_rate_;                // what turning rate do we want right now?
        if (attitude_mode_)                           // told an angle: the attitude loop decides
            want_rate = est_.ready() ? angle_step(attitude(), q_target_, dt) : Vec3{};

        Vec3 d = rate_step(want_rate, imu.gyro, dt);                          // roll, pitch, yaw pushes
        MixResult r = mix(p_.mixer, throttle, d.x, d.y, d.z, p_.motor_min);     // -> four motor commands
        m.u = r.u;
        limited_ = r.limited;
    } else {
        rate_.reset();  user_reset();  landed_still_s_ = 0;                                // no sensor: forget the I part, motors stay stopped
        have_last_ = false;
    }
    hal.write_motors(m);
}

// ---- typed code (piece 64b) ----
static bool user_numbers_ok(const double* v, double limit) {
    for (int i = 0; i < 3; ++i) if (!(std::fabs(v[i]) <= limit)) return false;     // written so that NaN fails too
    return true;
}

Vec3 Flight::angle_step(Quat q_est, Quat q_target, double dt) {
    if (hooks_.angle_update && !user_fault_) {
        const Vec3 e = attitude_error(q_est, q_target);
        UserAngleIn in{{e.x, e.y, e.z}, dt};  UserAngleOut out{{0, 0, 0}};
        hooks_.angle_update(&in, &out);
        if (user_numbers_ok(out.rate, kUserMaxRate)) return Vec3{out.rate[0], out.rate[1], out.rate[2]};
        user_fault_ = "angle loop: your code returned a number that is not finite or is above 50 rad/s; the built-in loops took over";
        rate_.reset();
    }
    return att_.update(q_est, q_target);
}

Vec3 Flight::rate_step(Vec3 target, Vec3 gyro, double dt) {
    if (hooks_.rate_update && !user_fault_) {
        UserRateIn in{{target.x, target.y, target.z}, {gyro.x, gyro.y, gyro.z}, dt};  UserRateOut out{{0, 0, 0}};
        hooks_.rate_update(&in, &out);
        if (user_numbers_ok(out.push, kUserMaxPush)) return Vec3{out.push[0], out.push[1], out.push[2]};
        user_fault_ = "rate loop: your code returned a number that is not finite or is above 2.0; the built-in loops took over";
        rate_.reset();
    }
    return rate_.update(target, gyro, dt);
}

void Flight::att_step(const ImuSample& imu) {
    att_ok_ = false;
    if (!imu.valid || !hooks_.att_update || user_fault_ || !est_.ready()) return;
    const double dt = (att_us_ && imu.t_us > att_us_) ? (double)(imu.t_us - att_us_) * 1e-6 : 0.0;     // 0 on the first call: the filter starts itself
    att_us_ = imu.t_us;
    const Euler e = to_euler(attitude());                    // the tilt for turning the compass reading into a heading: the latest we have
    UserAttIn in{{imu.gyro.x, imu.gyro.y, imu.gyro.z}, {imu.accel.x, imu.accel.y, imu.accel.z}, 0.0, 0.0, {tilt_fix_.x, tilt_fix_.y, tilt_fix_.z}, dt};
    if (mag_.ready()) { in.heading = mag_.heading_rad(e.roll, e.pitch);  in.heading_valid = 1.0; }
    UserAttOut out{{1, 0, 0, 0}};
    hooks_.att_update(&in, &out);
    const double n2 = out.q[0] * out.q[0] + out.q[1] * out.q[1] + out.q[2] * out.q[2] + out.q[3] * out.q[3];
    if (std::fabs(n2 - 1.0) <= kUserMaxQuatErr) {            // written so that NaN fails too
        q_user_ = normalized(Quat{out.q[0], out.q[1], out.q[2], out.q[3]});
        att_ok_ = true;
        return;
    }
    user_fault_ = "attitude filter: your code returned a quaternion that is not finite or whose length is not close to 1; the built-in loops and estimator took over";
    rate_.reset();
}

// ---- missions (piece 41) ----
Flight::MissionStart Flight::start_mission(int first) {
    if (!armed_) return MissionStart::NotArmed;
    if (!nav_.healthy()) return MissionStart::NoGps;
    if (mission_.empty() || first < 0 || first >= (int)mission_.size()) return MissionStart::Empty;
    if (mode_ != Mode::Hold) return MissionStart::NotFlying;          // be in the air and holding a height first
    if (p_.arm_check > 0.5 && !compass_ok()) return MissionStart::BadCompass;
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
        if (!(w.land && w.lat_deg == 0 && w.lon_deg == 0) && ((p_.fence_radius > 0 && std::hypot(n, e) > p_.fence_radius) || (p_.fence_alt > 0 && w.height_m > p_.fence_alt))) return MissionStart::OutsideFence;
    }
    for (auto& j : jumped_) j = 0;
    speed_mission_ = 0;  yaw_fixed_ = false;
    mission_running_ = true;  mission_done_ = false;  mission_idx_ = first;  leg_started_ = false;  wait_s_ = 0;  auto_hold_ = false;
    return MissionStart::Ok;
}

void Flight::run_mission(double dt) {
    if (!nav_.healthy()) return;                                      // no GPS: wait (the position code keeps it level)
    const Waypoint& w = mission_[mission_idx_];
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
    const Euler e = to_euler(attitude());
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
