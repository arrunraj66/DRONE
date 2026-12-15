#include "check.h"
#include "flight.h"
#include "lockstep.h"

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

int main() {
    std::puts("rate controller + mixer in the simulator");
    Cfg cfg(CFG_PATH);
    QuadParams qp = QuadParams::from_cfg(cfg);
    qp.prop_area_m2 = 0;                           // simple propellers: this test tumbles and falls, see piece 32
    qp.leg_drop_m = 0;                              // this test flies in free space: no feet, no ground (piece 31)
    Params fp;  fp.hover_throttle = hover_throttle(cfg);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    const double uh = fp.hover_throttle;

    // Put the simulated drone in the air at hover speed, 3 m up, with all four motors at hover throttle.
    auto start = [&](HalSim& hal) {
        hal.sim().set_motor_speed_to(uh);  hal.sim().s.pos = {0, 0, -3.0};
        MotorCommand m;  for (auto& u : m.u) u = uh;  hal.write_motors(m);
    };

    { // 1) step in turning rate: the real drone follows (this also proves the mixer signs match the physics)
        struct Case { const char* name; Vec3 target; int axis; };
        Case cases[3] = {{"roll", {1, 0, 0}, 0}, {"pitch", {0, 1, 0}, 1}, {"yaw", {0, 0, 0.5}, 2}};
        for (auto& c : cases) {
            HalSim hal(qp, 400, 0.0005);  start(hal);
            Flight f(fp);  f.set_target(uh, c.target);
            double worst = 0;
            for (int k = 0; k < 800; ++k) {                          // 2 s
                hal.tick();  f.step(hal);
                if (k > 400) {                                       // from 1 s on, it must be steady at the target
                    Vec3 w = hal.sim().s.omega;
                    double got = c.axis == 0 ? w.x : c.axis == 1 ? w.y : w.z;
                    double want = c.axis == 0 ? c.target.x : c.axis == 1 ? c.target.y : c.target.z;
                    worst = std::fmax(worst, std::fabs(got - want));
                }
            }
            char msg[120];  std::snprintf(msg, sizeof msg, "%s rate step: turning rate within 0.05 rad/s of the target from 1 s on (worst %.3f)", c.name, worst);
            CHECK(worst < 0.05, msg);
        }
    }
    { // 2) a kick: spinning at (3, -2, 1) rad/s with a target of zero: it must be stopped
        HalSim hal(qp, 400, 0.0005);  start(hal);
        hal.sim().s.omega = {3, -2, 1};
        Flight f(fp);
        double w1 = 0;
        for (int k = 0; k < 800; ++k) { hal.tick();  f.step(hal);  if (k == 399) w1 = norm(hal.sim().s.omega); }
        std::printf("        (turning rate after 1 s: %.3f rad/s, after 2 s: %.3f rad/s)\n", w1, norm(hal.sim().s.omega));
        CHECK(w1 < 0.1, "spinning at (3, -2, 1) rad/s (3.7 total): under 0.1 rad/s after 1 s");
        CHECK(norm(hal.sim().s.omega) < 0.03, "...and under 0.03 rad/s after 2 s (the slow tail is the I part unwinding)");
    }
    { // 3) a constant motor error: without control the drone tips over; with control it stays steady in turning rate
        std::array<double, 4> off{0.01, -0.01, 0.01, -0.01};          // front motors 1 percent stronger, rear weaker
        double w_free = 0, w_ctrl = 0;
        {   // no controller: the commands stay at plain hover throttle plus the error
            HalSim hal(qp, 400, 0.0005);  start(hal);
            MotorCommand m;  for (int i = 0; i < 4; ++i) m.u[i] = uh + off[i];  hal.write_motors(m);
            for (int k = 0; k < 400; ++k) hal.tick();                 // 1 s
            w_free = std::fabs(hal.sim().s.omega.y);
        }
        {   // with the controller
            HalSim hal(qp, 400, 0.0005);  start(hal);
            ImbalanceHal bad(hal, off);
            Flight f(fp);
            for (int k = 0; k < 1200; ++k) { hal.tick();  f.step(bad);  if (k >= 400) w_ctrl = std::fmax(w_ctrl, std::fabs(hal.sim().s.omega.y)); }
        }
        std::printf("        (pitch rate after 1 s: no controller %.2f rad/s; with controller, worst from 1 s to 3 s: %.3f rad/s)\n", w_free, w_ctrl);
        CHECK(w_free > 3.0, "without control, a 1 percent motor error makes the drone spin up fast (over 3 rad/s in 1 s)");
        CHECK(w_ctrl < 0.05, "with the rate controller, the same error leaves the turning rate under 0.05 rad/s");
    }
    { // 4) noisy, biased sensors: still calm
        SensorParams sp;  sp.gyro_noise = 0.002;  sp.accel_noise = 0.03;  sp.gyro_bias_sigma = 0.005;  sp.accel_bias_sigma = 0.05;
        HalSim hal(qp, 400, 0.0005, sp, 1);  start(hal);
        Flight f(fp);
        double worst = 0;
        for (int k = 0; k < 2000; ++k) { hal.tick();  f.step(hal);  if (k > 800) worst = std::fmax(worst, norm(hal.sim().s.omega)); }
        std::printf("        (worst true turning rate from 2 s to 5 s with noisy sensors: %.4f rad/s)\n", worst);
        CHECK(worst < 0.05, "noisy, biased sensors: the drone's real turning rate stays under 0.05 rad/s");
    }
    { // 5) the push is never allowed to take a motor out of range
        HalSim hal(qp, 400, 0.0005);  start(hal);
        Flight f(fp);  f.set_target(0.98, {20, 0, 0});               // a huge, impossible request
        bool inside = true, flagged = false;
        for (int k = 0; k < 100; ++k) {
            hal.tick();  f.step(hal);
            for (double v : hal.sim().s.motor_w) inside = inside && v >= 0 && v <= qp.w_max * 1.0001;
            flagged = flagged || f.motors_limited();
        }
        CHECK(inside && flagged, "impossible request: motors stay in range and the limit flag is raised");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
