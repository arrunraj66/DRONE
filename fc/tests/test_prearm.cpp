// test_prearm: the drone says no to arming when it is not fit to fly, says why, and lands when the GPS is gone too long (piece 42).
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "cfg.h"
#include "flight.h"
#include "hal_sim.h"
#include "run_setup.h"

// the simulator, with sensors that can be broken on purpose
struct BadHal : HalSim {
    using HalSim::HalSim;
    bool imu_dead = false, mag_none = false, mag_frozen = false, mag_turn = false;
    double mag_scale = 1.0, gyro_z_extra = 0.0;
    MagSample frozen_;  bool have_frozen_ = false;
    ImuSample read_imu() override {
        ImuSample s = HalSim::read_imu();
        if (imu_dead) s.valid = false;
        s.gyro.z += gyro_z_extra;
        return s;
    }
    MagSample read_mag() override {
        MagSample s = HalSim::read_mag();
        if (mag_none) return MagSample{};
        if (mag_frozen) { if (!have_frozen_) { frozen_ = s;  have_frozen_ = true; }  return frozen_; }
        have_frozen_ = false;
        if (mag_turn) { const double x = s.field_ut.x;  s.field_ut.x = -s.field_ut.y;  s.field_ut.y = x; }   // the field seems to point 90 degrees away
        s.field_ut.x *= mag_scale;  s.field_ut.y *= mag_scale;  s.field_ut.z *= mag_scale;
        return s;
    }
};

struct Rig {
    Cfg cfg{CFG_PATH}, sim_cfg{SIM_CFG_PATH};
    QuadParams qp;  RunSetup rs;  GpsParams gp;  double gps_hz;
    BadHal hal;  Flight f;
    static Params fparams(const QuadParams& q, const Cfg& c, const RunSetup& rs, double arm_check, double gps_fs) {
        Params p;  p.hover_throttle = hover_throttle(c, 2.0);  p.mixer = make_mixer(q.x, q.y, q.spin);
        p.mag_mount = rs.mag_mount;  p.est.tilt_gain = 0;  p.est.bias_gain = 0;  p.start_armed = false;
        p.arm_check = arm_check;  p.gps_fs_s = gps_fs;  return p;
    }
    explicit Rig(bool with_gps = true, double arm_check = 1.0, double gps_fs = 15.0)
        : qp(QuadParams::from_cfg(cfg)), rs(RunSetup::from_cfgs(cfg, sim_cfg)), gp(GpsParams::from_cfg(sim_cfg)), gps_hz(gps_rate_from_cfg(cfg)),
          hal(qp, rs), f(fparams(qp, cfg, rs, arm_check, gps_fs)) {
        if (with_gps) hal.enable_gps(gp, gps_hz, rs.seed);
        hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
        hal.sim().set_motor_speed_to(0);
    }
    void run(double seconds) {
        for (int k = 0, n = (int)(seconds * 400); k < n; ++k) { f.set_attitude_target(0, 0, 0, 0);  hal.tick();  f.step(hal); }
    }
    // run until the check is Ok (or the time is up); returns the seconds it took, or -1
    double until_ok(double max_s) {
        for (int k = 0, n = (int)(max_s * 400); k < n; ++k) {
            f.set_attitude_target(0, 0, 0, 0);  hal.tick();  f.step(hal);
            if (f.check_arm() == Flight::ArmCheck::Ok) return k / 400.0;
        }
        return -1;
    }
    double up() { return -hal.sim().s.pos.z; }
};
using AC = Flight::ArmCheck;

int main() {
    std::puts("arming checks and the GPS failsafe");

    { // 1) a healthy drone: not ready at first, ready once everything has settled
        Rig r;
        r.run(0.05);
        CHECK(r.f.check_arm() != AC::Ok, "at the very start it is not fit to fly yet");
        const double t = r.until_ok(20.0);
        std::printf("        (fit to fly after %.1f s)\n", t);
        CHECK(t > 0 && t < 12.0, "after a few seconds it is (barometer, GPS fix and compass all settled)");
        r.run(30.0);
        CHECK(r.f.check_arm() == AC::Ok, "and it stays fit while it sits still");
    }
    { // 2) no GPS
        Rig r(false);
        r.run(15.0);
        CHECK(r.f.check_arm() == AC::NoGps, "no GPS fitted: refused for the GPS");
        CHECK(std::string(Flight::arm_check_text(r.f.check_arm())).find("GPS") != std::string::npos, "and the words say GPS");
    }
    { // 3) compass problems
        Rig r;  r.run(15.0);
        CHECK(r.f.check_arm() == AC::Ok, "(fit to fly)");
        r.hal.mag_scale = 3.0;  r.run(1.0);
        CHECK(r.f.check_arm() == AC::CompassOff, "a magnetic field three times too strong (a magnet nearby): refused");
        r.hal.mag_scale = 1.0;  r.run(1.0);
        CHECK(r.f.check_arm() == AC::Ok, "and fine again when it goes away");
        r.hal.mag_turn = true;  r.run(0.2);
        CHECK(r.f.check_arm() == AC::CompassOff && std::fabs(r.f.compass_error_rad()) > 0.5, "a field that suddenly points 90 degrees away: the compass and the gyro disagree: refused");
        r.hal.mag_turn = false;  r.run(1.0);
        r.hal.mag_frozen = true;  r.run(2.0);
        CHECK(r.f.check_arm() == AC::NoCompass, "a compass that stopped updating: refused");
        Rig n;  n.hal.mag_none = true;  n.run(15.0);
        CHECK(n.f.check_arm() == AC::NoCompass, "no compass at all: refused");
    }
    { // 4) the IMU, a tilted start, and moving
        Rig a;  a.hal.imu_dead = true;  a.run(2.0);
        CHECK(a.f.check_arm() == AC::NoImu, "gyro and accelerometer not answering: refused");
        Rig b;  b.hal.sim().s.q = from_euler(0.5, 0, 0);  b.run(12.0);
        CHECK(b.f.check_arm() == AC::NotLevel || b.f.check_arm() == AC::NoImu, "resting on its side (0.5 rad): refused (not level)");
        Rig c;  c.run(15.0);
        c.hal.gyro_z_extra = 0.6;  c.run(0.5);
        CHECK(c.f.check_arm() == AC::Moving, "being turned about (0.6 rad/s): refused, keep it still");
    }
    { // 5) the checks can be switched off for bench work; only the sensors are still needed
        Rig r(false, 0.0);
        r.hal.mag_none = true;
        r.run(8.0);
        CHECK(r.f.check_arm() == AC::Ok, "ARM_CHECK = 0: no GPS and no compass is accepted");
        Rig d(false, 0.0);  d.hal.imu_dead = true;  d.run(1.0);
        CHECK(d.f.check_arm() == AC::NoImu, "but a dead IMU is never accepted");
    }
    { // 6) a mission will not start on a compass that cannot be trusted
        Rig r;  r.run(15.0);
        r.f.arm();  r.f.takeoff_to(5.0);  r.run(14.0);
        Waypoint w;  w.lat_deg = r.f.nav().origin().lat_deg + 0.0001;  w.lon_deg = r.f.nav().origin().lon_deg;  w.height_m = 5;
        r.f.set_mission({w});
        r.hal.mag_scale = 3.0;  r.run(0.5);
        CHECK(r.f.start_mission() == Flight::MissionStart::BadCompass, "in the air with a strange compass: the mission is refused");
        r.hal.mag_scale = 1.0;  r.run(1.5);
        CHECK(r.f.start_mission() == Flight::MissionStart::Ok, "with the compass fine again it starts");
    }
    { // 7) the GPS goes away for good while flying by it: after 15 s it lands
        Rig r;  r.run(15.0);
        r.f.arm();  r.f.takeoff_to(5.0);  r.run(14.0);
        CHECK(r.f.pos_mode() == Flight::PosMode::Hold, "(holding position by GPS)");
        r.hal.disable_gps();
        r.run(12.0);
        CHECK(r.f.mode() != Flight::Mode::Landing && r.f.failsafe_serial() == 0 && r.up() > 3.0, "GPS gone 12 s: still waiting, still in the air");
        r.run(6.0);
        CHECK(r.f.failsafe_serial() == 1 && (r.f.mode() == Flight::Mode::Landing || r.f.mode() == Flight::Mode::Landed), "gone 18 s: the failsafe starts a landing");
        r.run(30.0);
        std::printf("        (after the failsafe: height %.2f m, armed=%d)\n", r.up(), (int)r.f.armed());
        CHECK(!r.f.armed() && r.up() < 0.5, "it comes down and the motors stop");
    }
    { // 8) the failsafe can be switched off (GPS_FS_S = 0)
        Rig r(true, 1.0, 0.0);  r.run(15.0);
        r.f.arm();  r.f.takeoff_to(5.0);  r.run(14.0);
        r.hal.disable_gps();  r.run(40.0);
        CHECK(r.f.failsafe_serial() == 0 && r.f.armed() && r.up() > 3.0, "with GPS_FS_S = 0 it never lands by itself");
    }
    { // 9) a flight that never used the GPS is not affected
        Rig r(false, 0.0);  r.run(8.0);
        r.f.arm();  r.f.takeoff_to(5.0);  r.run(25.0);
        CHECK(r.f.failsafe_serial() == 0 && r.f.armed() && r.f.mode() != Flight::Mode::Landing, "no GPS and no position mode: the failsafe has nothing to guard");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
