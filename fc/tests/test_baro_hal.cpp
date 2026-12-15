#include <cmath>
#include <cstdio>
#include "check.h"
#include "baro_height.h"
#include "hal_sim.h"

// A HAL that has no barometer at all (like the ones the older tests use).
struct NoBaroHal : Hal {
    uint64_t now_us() const override { return 0; }
    ImuSample read_imu() override { return ImuSample{}; }
    void write_motors(const MotorCommand&) override {}
};

int main() {
    std::puts("barometer through the HAL, and height on the flight side");
    Cfg vc(CFG_PATH), sc(SIM_SENSORS_PATH);
    QuadParams qp = QuadParams::from_cfg(vc);
    RunSetup rs = RunSetup::from_cfgs(vc, sc);
    const double uh = hover_throttle(vc);

    { // a HAL without a barometer says so
        NoBaroHal h;
        CHECK(!h.read_baro().valid, "a HAL with no barometer returns valid = false (older code keeps working)");
    }
    { // the simulated HAL: no reading before the first one is due, then 50 new readings per second
        HalSim hal(qp, rs);
        hal.sim().set_motor_speed_to(uh);  hal.sim().s.pos = {0, 0, -3.0};
        MotorCommand m;  for (auto& u : m.u) u = uh;  hal.write_motors(m);
        hal.tick();
        CHECK(!hal.read_baro().valid, "right after the first tick there is no reading yet");
        int news = 0;  uint64_t last = 0;
        for (int k = 1; k < 400; ++k) { hal.tick();  BaroSample b = hal.read_baro();  if (b.valid && b.t_us != last) { ++news; last = b.t_us; } }
        std::printf("        (new readings seen in 1 s of 400 Hz ticks: %d)\n", news);
        CHECK(news == 50, "exactly 50 new readings in one second");
    }
    { // a HAL built the old way (no RunSetup) has no barometer
        HalSim hal(qp, 400, 0.0005);  hal.tick();
        CHECK(!hal.read_baro().valid, "a HalSim built the old way gives no barometer readings");
    }
    { // the flight side without a good reference: the standard sea-level pressure is wrong by tens of metres today
        HalSim hal(qp, rs);
        hal.sim().set_motor_speed_to(uh);  hal.sim().s.pos = {0, 0, 0.0};
        MotorCommand m;  for (auto& u : m.u) u = uh;  hal.write_motors(m);
        for (int k = 0; k < 40; ++k) hal.tick();
        double wrong = atmosphere::height_from_pressure(hal.read_baro().pressure_pa);     // assumes 101325 Pa
        std::printf("        (on the ground, assuming standard pressure the height reads %.1f m instead of 0)\n", wrong);
        CHECK(std::fabs(wrong) > 30, "assuming the standard sea-level pressure gives tens of metres of error: the reference must be learned");
    }
    { // learn the reference while standing still, then climb: the flight-side height follows the true climb
        HalSim hal(qp, rs);
        hal.sim().set_motor_speed_to(uh);  hal.sim().s.pos = {0, 0, -3.0};            // hovering 3 m up (the start counts as height 0)
        MotorCommand m;  for (auto& u : m.u) u = uh;  hal.write_motors(m);
        BaroHeight bh;
        const double start_h = 3.0;
        double rest_worst = 0, climb_worst = 0, sum_sq = 0;  int n_climb = 0;
        for (int k = 0; k < 4 * 400; ++k) {                                            // 4 s
            const double t = (k + 1) * 0.0025;
            if (t > 1.0) for (auto& u : m.u) u = uh + 0.03;                            // from 1 s: a bit more power, the drone climbs
            hal.write_motors(m);
            hal.tick();
            bh.update(hal.read_baro());
            if (!bh.ready()) continue;
            const double true_rel = -hal.sim().s.pos.z - start_h;
            const double err = bh.height_m() - true_rel;
            if (t <= 1.0) rest_worst = std::fmax(rest_worst, std::fabs(err));
            else { climb_worst = std::fmax(climb_worst, std::fabs(err));  sum_sq += err * err;  ++n_climb; }
        }
        const double climbed = -hal.sim().s.pos.z - start_h;
        std::printf("        (reference learned: %.1f Pa; climbed %.2f m in 3 s; height error at rest max %.3f m, during climb max %.3f m, rms %.3f m)\n",
                    bh.reference_pa(), climbed, rest_worst, climb_worst, std::sqrt(sum_sq / n_climb));
        CHECK(bh.ready(), "the reference is learned from the first readings");
        CHECK(climbed > 3.0, "the drone really climbed several metres");
        CHECK(rest_worst < 0.5, "standing still: the height reads 0 within 0.5 m (noise of the chip)");
        CHECK(climb_worst < 0.8, "during the climb the height follows the truth within 0.8 m (noise, drift and delay)");
    }
    { // a repeated reading (same time stamp) is not counted twice
        BaroHeight bh;
        BaroSample s;  s.valid = true;  s.t_us = 20000;  s.pressure_pa = 100000;
        for (int i = 0; i < 10; ++i) bh.update(s);
        BaroHeightParams p3;  p3.reference_samples = 3;  BaroHeight b3(p3);
        for (int i = 0; i < 10; ++i) b3.update(s);
        CHECK(!bh.ready() && !b3.ready(), "the same reading offered 10 times counts once (reference of 25 or even 3 readings is not complete)");
        s.t_us = 40000;  b3.update(s);  s.t_us = 60000;  b3.update(s);
        CHECK(b3.ready(), "three different readings complete a reference of 3");
    }
    { // the loop rate must not be below the chip rate
        bool refused = false;
        try {
            FILE* f = std::fopen("/tmp/test_baro_hal_v.cfg", "w");
            FILE* in = std::fopen(CFG_PATH, "r");  int ch;  while ((ch = std::fgetc(in)) != EOF) std::fputc(ch, f);
            std::fputs("\nloop.rate_hz = 40\nbaro.rate_hz = 50\n", f);  std::fclose(in);  std::fclose(f);
            RunSetup::from_cfgs(Cfg("/tmp/test_baro_hal_v.cfg"), sc);
        } catch (const std::exception&) { refused = true; }
        CHECK(refused, "a barometer faster than the flight loop is refused");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
