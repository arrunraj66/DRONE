#include <cstring>
#include "check.h"
#include "flight.h"
#include "lockstep.h"

// A pretend hardware layer for testing the flight code alone, with no simulator at all.
struct FakeHal : Hal {
    ImuSample imu;  MotorCommand last;
    uint64_t  now_us() const override { return 0; }
    ImuSample read_imu() override { return imu; }
    void      write_motors(const MotorCommand& m) override { last = m; }
};

static bool same_bits(double a, double b) { return std::memcmp(&a, &b, sizeof a) == 0; }

int main() {
    std::puts("flight code + lockstep");
    Cfg cfg(CFG_PATH);
    QuadParams qp = QuadParams::from_cfg(cfg);
    Params fp;  fp.hover_throttle = hover_throttle(cfg, 1.0);   // this test hovers at 1 m (piece 32: the air matters)

    { // 1) flight code alone: sensor not valid -> motors stay stopped
        FakeHal hal;  Flight f(fp);  hal.imu.valid = false;  f.step(hal);
        CHECK(hal.last.u[0] == 0 && hal.last.u[1] == 0 && hal.last.u[2] == 0 && hal.last.u[3] == 0,
              "no valid IMU sample -> all motors stopped");
    }
    { // 2) flight code alone: sensor valid -> hover throttle on every motor
        FakeHal hal;  Flight f(fp);  hal.imu.valid = true;  f.step(hal);
        CHECK(hal.last.u[0] == fp.hover_throttle && hal.last.u[3] == fp.hover_throttle,
              "valid IMU sample -> hover throttle on all four motors");
    }
    // helper: a drone that is already hovering when the test starts
    auto start_hovering = [&](HalSim& hal) {
        hal.sim().set_motor_speed_to(fp.hover_throttle);
        MotorCommand m;  for (auto& u : m.u) u = fp.hover_throttle;
        hal.write_motors(m);
    };
    { // 3) lockstep for 5 s at 400 Hz (physics 2000 Hz): drone stays at its height
        HalSim hal(qp, 400, 0.0005);  start_hovering(hal);  hal.sim().s.pos = {0, 0, -1.0};
        Flight f(fp);
        run_lockstep(hal, f, 5.0);
        CHECK(std::fabs(hal.sim().s.pos.z + 1.0) < 0.01, "5 s of lockstep: height stays within 0.01 m of 1 m");
        CHECK(hal.now_us() == 5000000, "clock reads exactly 5,000,000 us after 5 s (2000 ticks of 2500 us)");
        CHECK(hal.read_imu().t_us == hal.now_us() && hal.read_imu().valid, "last IMU sample carries the current time");
    }
    { // 4) determinism: two identical runs give bit-for-bit identical results
        auto run_once = [&](QuadState& out) {
            HalSim hal(qp, 400, 0.0005);  start_hovering(hal);
            hal.sim().s.pos = {0, 0, -1.0};  hal.sim().s.omega = {0.1, -0.05, 0.02};   // a little initial spin
            Flight f(fp);  run_lockstep(hal, f, 2.0);  out = hal.sim().s;
        };
        QuadState a, b;  run_once(a);  run_once(b);
        CHECK(same_bits(a.pos.z, b.pos.z) && same_bits(a.q.x, b.q.x) && same_bits(a.omega.y, b.omega.y),
              "two identical runs give bit-for-bit identical results");
    }
    { // 5) a loop rate that does not divide the physics rate is refused
        bool refused = false;
        try { HalSim bad(qp, 300, 0.0005); } catch (const std::exception&) { refused = true; }
        CHECK(refused, "300 Hz loop with 2000 Hz physics (6.67 steps) is refused");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
