#include "check.h"
#include "flight.h"
#include "lockstep.h"

// These tests check the attitude loop itself, so the estimator is set to "gyro only" and the sensors are perfect.
// (With the normal estimator the loop would be holding a wrong estimate: see demo_attitude.)

static const double R2D = 180.0 / 3.14159265358979;

// A hardware layer that adds a constant error to the motor commands, like a slightly weak or bent motor.
struct ImbalanceHal : Hal {
    HalSim& s;  std::array<double, 4> offset;
    ImbalanceHal(HalSim& sim, std::array<double, 4> off) : s(sim), offset(off) {}
    uint64_t  now_us() const override { return s.now_us(); }
    ImuSample read_imu() override { return s.read_imu(); }
    void      write_motors(const MotorCommand& m) override {
        MotorCommand n = m;  for (int i = 0; i < 4; ++i) n.u[i] += offset[i];
        s.write_motors(n);
    }
};

struct Result {
    Euler end;                                  // TRUE attitude at the end (radians)
    Euler est_end;                              // what the estimator thought at the end (radians)
    Euler peak;                                 // biggest absolute angle reached on each axis (radians)
    double max_rate = 0;                        // biggest turning rate on any axis (rad/s)
    bool limited = false;                       // was the motor limit flag ever raised?
};

// Hold an attitude target for `seconds` and report what the drone did.
static Result hold(const QuadParams& qp, const Params& fp, double roll_deg, double pitch_deg, double yaw_deg,
                   double seconds, Vec3 start_omega = {0, 0, 0}, std::array<double, 4> offset = {0, 0, 0, 0}) {
    HalSim hal(qp, 400, 0.0005);
    hal.sim().set_motor_speed_to(fp.hover_throttle);  hal.sim().s.pos = {0, 0, -3.0};  hal.sim().s.omega = start_omega;
    MotorCommand m;  for (auto& u : m.u) u = fp.hover_throttle;  hal.write_motors(m);
    ImbalanceHal bad(hal, offset);
    Flight f(fp);
    Result r{};  r.peak = {0, 0, 0};
    for (int k = 0; k < (int)(seconds * 400); ++k) {
        f.set_attitude_target(fp.hover_throttle, roll_deg / R2D, pitch_deg / R2D, yaw_deg / R2D);
        hal.tick();  f.step(bad);
        Euler e = to_euler(hal.sim().s.q);
        r.peak.roll  = std::fmax(r.peak.roll,  std::fabs(e.roll));
        r.peak.pitch = std::fmax(r.peak.pitch, std::fabs(e.pitch));
        r.peak.yaw   = std::fmax(r.peak.yaw,   std::fabs(e.yaw));
        const Vec3 w = hal.sim().s.omega;
        r.max_rate = std::fmax(r.max_rate, std::fmax(std::fabs(w.x), std::fmax(std::fabs(w.y), std::fabs(w.z))));
        r.limited = r.limited || f.motors_limited();
        r.end = e;
        r.est_end = to_euler(f.estimator().attitude());
    }
    return r;
}

int main() {
    std::puts("attitude loop in the simulator (gyro-only estimator, perfect sensors)");
    Cfg cfg(CFG_PATH);
    QuadParams qp = QuadParams::from_cfg(cfg);
    qp.leg_drop_m = 0;                              // this test flies in free space: no feet, no ground (piece 31)
    Params fp;  fp.hover_throttle = hover_throttle(cfg);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;

    { // 1) one axis at a time: arrives, does not overshoot
        Result r = hold(qp, fp, 10, 0, 0, 3.0);
        std::printf("        (roll 10: peak %.2f deg, at 3 s %.3f deg)\n", r.peak.roll * R2D, r.end.roll * R2D);
        CHECK(r.peak.roll * R2D < 10.5 && std::fabs(r.end.roll * R2D - 10) < 0.05, "roll +10 deg: overshoot under 0.5 deg, within 0.05 deg at 3 s");
        r = hold(qp, fp, 0, 10, 0, 3.0);
        CHECK(r.peak.pitch * R2D < 10.5 && std::fabs(r.end.pitch * R2D - 10) < 0.05, "pitch +10 deg: overshoot under 0.5 deg, within 0.05 deg at 3 s");
        r = hold(qp, fp, -10, 0, 0, 3.0);
        CHECK(std::fabs(r.end.roll * R2D + 10) < 0.05, "roll -10 deg: the other direction works too");
        r = hold(qp, fp, 0, 0, 30, 3.0);
        std::printf("        (yaw 30: peak %.2f deg, at 3 s %.3f deg)\n", r.peak.yaw * R2D, r.end.yaw * R2D);
        CHECK(r.peak.yaw * R2D < 30.5 && std::fabs(r.end.yaw * R2D - 30) < 0.5, "yaw +30 deg: overshoot under 0.5 deg, within 0.5 deg at 3 s");
    }
    { // 2) all three at once
        Result r = hold(qp, fp, 8, -6, 20, 4.0);
        std::printf("        (8, -6, 20: at 4 s %.3f, %.3f, %.3f deg)\n", r.end.roll * R2D, r.end.pitch * R2D, r.end.yaw * R2D);
        CHECK(std::fabs(r.end.roll * R2D - 8) < 0.2 && std::fabs(r.end.pitch * R2D + 6) < 0.2 && std::fabs(r.end.yaw * R2D - 20) < 0.5,
              "roll 8, pitch -6, yaw 20 together: all within tolerance at 4 s");
    }
    { // 3) a big request: the turning rate limit is respected
        Result r = hold(qp, fp, 80, 0, 0, 4.0);
        std::printf("        (roll 80: fastest turn %.2f rad/s, at 4 s %.2f deg, limit flag %d)\n", r.max_rate, r.end.roll * R2D, r.limited);
        // The request is limited to 3.5 rad/s, but the rate loop overshoots a sudden big demand a little (measured 19 percent).
        CHECK(r.max_rate < 3.5 * 1.3, "80 deg of roll: real turning rate stays within 30 percent of the 3.5 rad/s limit");
        CHECK(std::fabs(r.end.roll * R2D - 80) < 1.0, "...and still arrives (within 1 deg at 4 s)");
    }
    { // 4) a kick: spinning at (3, -2, 1) rad/s, target level: the loop brings the drone back to level
        Result r = hold(qp, fp, 0, 0, 0, 4.0, {3, -2, 1});
        std::printf("        (after the kick, at 4 s: TRUE %.3f, %.3f, %.3f deg; ESTIMATED %.3f, %.3f, %.3f deg)\n",
                    r.end.roll * R2D, r.end.pitch * R2D, r.end.yaw * R2D, r.est_end.roll * R2D, r.est_end.pitch * R2D, r.est_end.yaw * R2D);
        CHECK(std::fabs(r.est_end.roll * R2D) < 0.1 && std::fabs(r.est_end.pitch * R2D) < 0.1 && std::fabs(r.est_end.yaw * R2D) < 0.2,
              "kick of (3, -2, 1) rad/s: the loop brings the ESTIMATED attitude back to level (within 0.1 deg) and heading (within 0.2 deg)");
        // The gyro-only estimator adds about 0.6 deg of integration error during the violent first 0.4 s of the spin.
        CHECK(std::fabs(r.end.roll * R2D) < 1.0 && std::fabs(r.end.pitch * R2D) < 1.0 && std::fabs(r.end.yaw * R2D) < 1.0,
              "...and the TRUE attitude is within 1 deg (the rest is the estimator's own error after a violent spin)");
    }
    { // 5) a bent motor: 1 percent more on the front, less on the rear. Holding level must still work
        Result r = hold(qp, fp, 0, 0, 0, 4.0, {0, 0, 0}, {0.01, -0.01, 0.01, -0.01});
        std::printf("        (1 percent motor error, at 4 s: roll %.3f, pitch %.3f deg)\n", r.end.roll * R2D, r.end.pitch * R2D);
        CHECK(std::fabs(r.end.roll * R2D) < 0.5 && std::fabs(r.end.pitch * R2D) < 0.5, "1 percent motor error: held within 0.5 deg of level");
    }
    { // 6) the last command wins: switch from an angle target to a turning-rate target
        HalSim hal(qp, 400, 0.0005);
        hal.sim().set_motor_speed_to(fp.hover_throttle);  hal.sim().s.pos = {0, 0, -3.0};
        MotorCommand m;  for (auto& u : m.u) u = fp.hover_throttle;  hal.write_motors(m);
        Flight f(fp);
        for (int k = 0; k < 400; ++k) { f.set_attitude_target(fp.hover_throttle, 0, 0, 0);  hal.tick();  f.step(hal); }
        double worst = 0;
        for (int k = 0; k < 400; ++k) {
            f.set_target(fp.hover_throttle, {0, 0, 0.5});                 // now: "turn at 0.5 rad/s in yaw"
            hal.tick();  f.step(hal);
            if (k > 200) worst = std::fmax(worst, std::fabs(hal.sim().s.omega.z - 0.5));
        }
        CHECK(worst < 0.05, "after set_target(rate), the drone follows the rate target (yaw 0.5 rad/s within 0.05)");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
