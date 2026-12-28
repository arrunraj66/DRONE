// flight.h: the flight code. It only knows the Hal interface, never the simulator.
#pragma once
#include "attitude_ctrl.h"
#include "est.h"
#include "height_ctrl.h"
#include "height_est.h"
#include "geofence.h"
#include <initializer_list>
#include "hal.h"
#include "mag_heading.h"
#include "mission.h"
#include "mixer.h"
#include "nav_est.h"
#include "pos_ctrl.h"
#include "rate.h"
#include "user_api.h"

struct Params {
    double          hover_throttle = 0;     // motor command that holds the drone up (0..1)
    double          motor_min      = 0.05;  // lowest motor command while flying (keeps the motors spinning)
    EstParams       est;                    // estimator settings
    AttitudeParams  att;                    // attitude loop gains and limits
    RateParams      rate;                   // rate controller gains
    MixerTable      mixer;                  // how roll / pitch / yaw pushes map to the motors
    HeightEstParams height_est;             // how high are we, and how fast are we going up
    HeightParams    height;                 // the height-holding loops
    NavEstParams    nav;                    // position and speed from the GPS (piece 40)
    MagMount        mag_mount;              // how the compass chip sits on the drone, and its calibration (vehicle.cfg)
    Vec3            acc_off{0, 0, 0};       // accelerometer calibration: corrected = (raw - off) * scale, m/s^2
    Vec3            acc_scale{1, 1, 1};
    Vec3            gyro_off{0, 0, 0};      // gyro calibration: corrected = raw - off, rad/s
    double          yaw_gain = 0.5;         // 1/s: how hard the compass pulls the heading estimate (0 = ignore the compass)
    PosParams       pos;                    // holding a spot / flying to one
    double          wp_radius = 2.0;        // m: a mission waypoint counts as reached when the drone is this close
    double          arm_check = 1.0;        // 1 = refuse to arm unless GPS, compass, level and still are all fine (0 = bench work, only the barometer is required)
    double          gps_fs_s = 15.0;        // s: flying by GPS and it has been lost this long: land (0 = never)
    double          batt_low_pct = 20;      // %: the link warns below this
    double          batt_crit_pct = 10;     // %: flying and the battery is below this: land now (0 = never)
    double          link_fs_s = 5.0;        // s: the ground station has been silent this long while flying: fly home and land (0 = never)
    double          fence_radius = 100;     // m around the launch point (0 = no limit)
    double          fence_alt = 50;         // m above the ground (0 = no limit)
    bool            start_armed = true;     // older code and the tests expect the motors live from the start.
                                            // A real flight controller sets this false and waits to be armed.
    bool            idle_until_takeoff = false;   // true: after arm the motors only idle until take-off is asked
    double          takeoff_climb = 1.5;    // m/s, how briskly it leaves the ground
    double          land_climb    = 0.6;    // m/s, how gently it comes back down
};

class Flight {
public:
    explicit Flight(const Params& p)
        : p_(p), est_(p.est), att_(p.att), rate_(p.rate), throttle_(p.hover_throttle),
          hgt_(p.height_est), height_(p.height), nav_(p.nav), mag_(p.mag_mount), pos_ctrl_(p.pos), armed_(p.start_armed) { height_.reset(p.hover_throttle); }

    // Two ways to command the drone. The last one called wins. Until one is called: hover, do not turn.
    // 1) By turning rate (rad/s, body axes): "turn at this speed".
    void set_target(double throttle, Vec3 rate_rad_s) {
        throttle_ = throttle;  target_rate_ = rate_rad_s;  attitude_mode_ = false;
    }
    // 2) By angle (radians): "point like this". Roll right side down +, pitch nose up +, yaw nose right +.
    //    Yaw is measured from where the drone was pointing when the estimator started (no compass yet).
    void set_attitude_target(double throttle, double roll, double pitch, double yaw) {
        throttle_ = throttle;  q_target_ = from_euler(roll, pitch, yaw);  attitude_mode_ = true;
        if (!mission_running_ && std::fabs(yaw - yaw_cmd_) > 0.02) yaw_fixed_ = false;     // the pilot turned: forget the mission's heading
        roll_cmd_ = roll;  pitch_cmd_ = pitch;  yaw_cmd_ = yaw;
    }

    // ---- height: the drone flies itself up and down, instead of a hand on the throttle ----
    // Which of these is running decides where the throttle comes from. Roll, pitch and yaw are unaffected:
    // whoever is flying still says which way to point.
    enum class Mode { Stick, Hold, TakingOff, Landing, Landed };

    void arm()    { waiting_ = p_.idle_until_takeoff;  armed_ = true;  height_.reset(p_.hover_throttle);  user_reset(); }
    void disarm() { yaw_fixed_ = false;  armed_ = false;  mode_ = Mode::Stick;  pos_mode_ = PosMode::Off;  auto_hold_ = false;  mission_running_ = false; }
    bool armed() const { return armed_; }
    bool waiting() const { return armed_ && waiting_; }     // armed, still on the ground

    void takeoff_to(double height_m) { arm();  yaw_fixed_ = false;  waiting_ = false;  target_m_ = height_m;  mode_ = Mode::TakingOff;  auto_hold_ = true;  mission_running_ = false; }   // and stay over the spot, as soon as the GPS is up
    void land()                      { mode_ = Mode::Landing;  landed_still_s_ = 0;  mission_running_ = false; }
    void hold_height(double height_m) { target_m_ = height_m;  mode_ = Mode::Hold;  mission_running_ = false; }
    void fly_by_stick()              { mode_ = Mode::Stick;  mission_running_ = false; }

    // ---- position (piece 40): needs a GPS. Without one these return false and the drone just stays level. ----
    // While a position mode is on, the drone chooses its own roll and pitch; the caller still chooses the yaw.
    enum class PosMode { Off, Hold, GoTo };
    bool hold_position() {                                   // stay where we are
        if (!nav_.ready()) return false;
        pos_n_ = nav_.north_m();  pos_e_ = nav_.east_m();  pos_mode_ = PosMode::Hold;  pos_ctrl_.reset();  auto_hold_ = false;  mission_running_ = false;  return true;
    }
    bool go_to(double north_m, double east_m) {              // fly to a spot (metres north / east of the first GPS fix)
        if (!nav_.ready() || !path_clear(north_m, east_m)) return false;
        pos_n_ = north_m;  pos_e_ = east_m;  pos_mode_ = PosMode::GoTo;  pos_ctrl_.reset();  auto_hold_ = false;  mission_running_ = false;  return true;
    }
    void free_position() { yaw_fixed_ = false;  pos_mode_ = PosMode::Off;  auto_hold_ = false;  mission_running_ = false; }
    PosMode pos_mode() const { return pos_mode_; }
    bool   pos_active() const { return pos_mode_ != PosMode::Off && nav_.healthy(); }    // the drone is really flying by GPS right now
    bool   gps_ok() const { return nav_.healthy(); }
    double target_north() const { return pos_n_; }
    double target_east() const { return pos_e_; }
    const NavEstimator& nav() const { return nav_; }
    double dist_to_target() const { return std::hypot(pos_n_ - nav_.north_m(), pos_e_ - nav_.east_m()); }

    // ---- before arming (piece 42): is the drone fit to fly? First problem found, or Ok ----
    enum class ArmCheck { Ok, NoImu, NoBaro, NotLevel, Moving, NoGps, NoCompass, CompassOff };
    ArmCheck check_arm() const;
    static const char* arm_check_text(ArmCheck c);
    bool compass_ok() const;                                 // a fresh reading, a believable strength, and it agrees with the gyro heading
    double compass_error_rad() const { return yaw_err_; }    // how far the compass and the gyro heading disagree
    long failsafe_serial() const { return failsafe_serial_; }   // counts up each time a failsafe acts (see gps_fs_s)
    const char* failsafe_text() const { return failsafe_text_; }   // what the last one did, in words

    // ---- failsafes (piece 43) ----
    // The link tells the flight code two things it cannot know itself: how full the battery is, and how long ago the
    // ground station was last heard. Then: a critical battery lands, a silent ground station sends the drone home
    // (and lands there), and leaving the fence stops the drone where it is.
    void report_battery_pct(double pct) { batt_pct_ = pct; }    // -1 = unknown (then there is no battery failsafe)
    void report_link_age_s(double s)    { link_age_ = s; }      // -1 = the ground station has never been heard (then no link failsafe)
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

    // ---- missions (piece 41): fly the list of waypoints one after the other ----
    // Any other command (hold, go to, land, take off, a new height, stick flying, disarm) ends the mission at once.
    enum class MissionStart { Ok, NotArmed, NoGps, Empty, NotFlying, TooFar, BadCompass, OutsideFence };
    template <class List>                                    // a std::vector, a std::array, ...: anything with size() and []
    bool set_mission(const List& w) {                        // refused while one is being flown
        if (mission_running_ || (int)w.size() > MISSION_MAX) return false;
        mission_.n = 0;  for (const Waypoint& p : w) mission_.items[mission_.n++] = p;
        return true;
    }
    bool set_mission(std::initializer_list<Waypoint> w) { return set_mission<std::initializer_list<Waypoint>>(w); }
    const MissionList& mission() const { return mission_; }
    MissionStart start_mission(int first = 0);
    void stop_mission() { if (mission_running_) hold_position(); }          // hold_position() ends it
    bool mission_running() const { return mission_running_; }
    bool mission_completed() const { return mission_done_; }               // the last one ended on its own (not stopped)
    int  mission_index() const { return mission_idx_; }                    // the item being flown to
    long mission_reached_serial() const { return reached_serial_; }        // counts up each time an item is reached
    int  mission_reached_seq() const { return reached_seq_; }

    Mode   mode() const        { return mode_; }
    double height_m() const    { return hgt_.height_m(); }    // what the drone believes, not the truth
    double climb_mps() const   { return hgt_.climb_mps(); }
    double height_target() const { return target_m_; }
    const HeightEstimator& height_estimator() const { return hgt_; }

    // ---- typed code (piece 64b) ----
    // The PC side may hand over functions it compiled from code typed on the page. They are plain function pointers: this
    // file never loads anything itself, so the same flight code still goes on the board. Each function is optional.
    // If one returns a number that is not finite, or far beyond anything sensible, ALL typed code is switched off, the
    // built-in loops take over from that step, and the reason is kept. Handing over other functions, or none at all, clears the fault.
    struct UserHooks {
        UserResetFn       rate_reset = nullptr, angle_reset = nullptr;
        UserRateUpdateFn  rate_update = nullptr;
        UserAngleUpdateFn angle_update = nullptr;
        UserResetFn       att_reset = nullptr;                       // the attitude filter (piece 64f)
        UserAttUpdateFn   att_update = nullptr;
    };
    void set_user_hooks(const UserHooks& h) { hooks_ = h;  user_fault_ = nullptr;  ++user_serial_;  user_reset(); }
    const char* user_fault() const { return user_fault_; }              // nullptr = none; otherwise why typed code was switched off
    long user_serial() const { return user_serial_; }                   // counts up each time set_user_hooks is called
    bool user_rate_active() const { return hooks_.rate_update && !user_fault_; }
    bool user_angle_active() const { return hooks_.angle_update && !user_fault_; }
    bool user_att_active() const { return att_ok_; }                    // the attitude the whole flight code uses this step comes from typed code
    // The attitude the flight code really uses: your filter's if one is on and working, else the built-in estimator's (which always runs, as the fallback).
    Quat attitude() const { return att_ok_ ? q_user_ : est_.attitude(); }
    static constexpr double kUserMaxQuatErr = 0.1;                      // a quaternion whose length is further than this from 1 is nonsense
    static constexpr double kUserMaxRate = 50.0;                        // rad/s: a wanted turning rate above this is nonsense (the built-in limit is 3.5)
    static constexpr double kUserMaxPush = 2.0;                         // a roll, pitch or yaw push above this is nonsense (the built-in ones stay under 0.3)

    void step(Hal& hal);                                   // run once per IMU sample
    const AttitudeEstimator& estimator() const { return est_; }
    bool motors_limited() const { return limited_; }       // true if the last push was too big and was cut back
    // Live tuning, used by the ground station. Gains take effect at once. A new hover_throttle is used from the next arm.
    const Params& params() const { return p_; }
    void set_params(const Params& p) { p_ = p;  rate_.set_params(p.rate);  att_.set_params(p.att);  height_.set_params(p.height);  nav_.set_params(p.nav);  pos_ctrl_.set_params(p.pos);  mag_.set_mount(p.mag_mount); }
private:
    Params             p_;
    AttitudeEstimator  est_;
    AttitudeController att_;
    RateController     rate_;
    double             throttle_;
    Vec3               target_rate_;
    Quat               q_target_;
    bool               attitude_mode_ = false;
    HeightEstimator    hgt_;
    HeightController   height_;
    NavEstimator       nav_;
    MagHeading         mag_;
    bool               yaw_synced_ = false;
    uint64_t           last_yaw_us_ = 0;
    PositionController pos_ctrl_;
    PosMode            pos_mode_ = PosMode::Off;
    bool               auto_hold_ = false, pos_was_active_ = false;
    bool               waiting_ = false;
    double             pos_n_ = 0, pos_e_ = 0, roll_cmd_ = 0, pitch_cmd_ = 0, yaw_cmd_ = 0;
    void run_mission(double dt);
    void refresh_fence();                                    // the shapes in metres, once there is a map
    void fence_step();
    GeoFence fence_;  LocalFence local_;  RallyList rally_;
    bool local_stale_ = false, zone_out_ = false, yaw_fixed_ = false;
    double safe_n_ = 0, safe_e_ = 0, home_n_ = 0, home_e_ = 0, rtl_n_ = 0, rtl_e_ = 0, yaw_mission_ = 0, speed_mission_ = 0;
    uint8_t jumped_[MISSION_MAX] = {};
    long release_serial_ = 0;
    bool imu_ok_ = false;
    uint64_t imu_us_ = 0;                                    // time of the newest IMU sample, armed or not
    double gyro_mag_ = 0, yaw_err_ = 0, gps_lost_s_ = 0;
    long failsafe_serial_ = 0;
    const char* failsafe_text_ = "";
    double batt_pct_ = -1, link_age_ = -1;
    bool rtl_ = false, link_done_ = false, fence_out_ = false;
    MissionList mission_;
    bool               mission_running_ = false, leg_started_ = false, mission_done_ = false;
    int                mission_idx_ = 0, reached_seq_ = 0;
    long               reached_serial_ = 0;
    double             wait_s_ = 0;
    Mode               mode_ = Mode::Stick;
    bool               armed_ = true;
    double             target_m_ = 0, landed_still_s_ = 0;
    uint64_t           last_us_ = 0;
    bool               have_last_ = false, limited_ = false;
    UserHooks          hooks_;
    const char*        user_fault_ = nullptr;
    long               user_serial_ = 0;
    Quat q_user_;  bool att_ok_ = false;  uint64_t att_us_ = 0;  Vec3 tilt_fix_;       // tilt_fix_: the GPS tilt fix of the step before, handed to the typed filter
    void att_step(const ImuSample& imu);                     // the attitude filter: typed code if it is on, else nothing (the built-in estimator is used)
    void user_reset() { att_us_ = 0;  att_ok_ = false;  if (user_fault_) return;  if (hooks_.rate_reset) hooks_.rate_reset();  if (hooks_.angle_reset) hooks_.angle_reset();  if (hooks_.att_reset) hooks_.att_reset(); }
    Vec3 angle_step(Quat q_est, Quat q_target, double dt);   // the angle loop: typed code if it is on, else the built-in one
    Vec3 rate_step(Vec3 target, Vec3 gyro, double dt);       // the rate loop: the same
};
