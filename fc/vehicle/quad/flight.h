// flight.h: the flight code. It only knows the Hal interface, never the simulator.
#pragma once
#include "attitude_ctrl.h"
#include "est.h"
#include "height_ctrl.h"
#include "height_est.h"
#include <initializer_list>
#include "hal.h"
#include "mag_heading.h"
#include "mission.h"
#include "mixer.h"
#include "nav_est.h"
#include "pos_ctrl.h"
#include "rate.h"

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
        roll_cmd_ = roll;  pitch_cmd_ = pitch;  yaw_cmd_ = yaw;
    }

    // ---- height: the drone flies itself up and down, instead of a hand on the throttle ----
    // Which of these is running decides where the throttle comes from. Roll, pitch and yaw are unaffected:
    // whoever is flying still says which way to point.
    enum class Mode { Stick, Hold, TakingOff, Landing, Landed };

    void arm()    { armed_ = true;  height_.reset(p_.hover_throttle); }
    void disarm() { armed_ = false;  mode_ = Mode::Stick;  pos_mode_ = PosMode::Off;  auto_hold_ = false;  mission_running_ = false; }
    bool armed() const { return armed_; }

    void takeoff_to(double height_m) { arm();  target_m_ = height_m;  mode_ = Mode::TakingOff;  auto_hold_ = true;  mission_running_ = false; }   // and stay over the spot, as soon as the GPS is up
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
        if (!nav_.ready()) return false;
        pos_n_ = north_m;  pos_e_ = east_m;  pos_mode_ = PosMode::GoTo;  pos_ctrl_.reset();  auto_hold_ = false;  mission_running_ = false;  return true;
    }
    void free_position() { pos_mode_ = PosMode::Off;  auto_hold_ = false;  mission_running_ = false; }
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
    bool return_home() {                                        // fly back over the launch point, then land
        if (!nav_.healthy()) return false;
        if (!go_to(0, 0)) return false;
        rtl_ = true;  return true;
    }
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

    void step(Hal& hal);                                   // run once per IMU sample
    const AttitudeEstimator& estimator() const { return est_; }
    bool motors_limited() const { return limited_; }       // true if the last push was too big and was cut back
    // Live tuning, used by the ground station. Gains take effect at once. A new hover_throttle is used from the next arm.
    const Params& params() const { return p_; }
    void set_params(const Params& p) { p_ = p;  rate_.set_params(p.rate);  att_.set_params(p.att);  height_.set_params(p.height);  nav_.set_params(p.nav);  pos_ctrl_.set_params(p.pos); }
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
    double             pos_n_ = 0, pos_e_ = 0, roll_cmd_ = 0, pitch_cmd_ = 0, yaw_cmd_ = 0;
    void run_mission(double dt);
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
};
