#include <cmath>
#include <cstdio>
#include "check.h"
#include "flight.h"
#include "hal_sim.h"

static const double R2D = 180.0 / 3.14159265358979;

// Copies a file and appends override lines (the last line of a key wins). Returns the new path.
static std::string with_extra(const char* src, const char* name, const char* extra) {
    std::string out_path = std::string("/tmp/test_run_setup_") + name + ".cfg";
    FILE* in = std::fopen(src, "r");  FILE* out = std::fopen(out_path.c_str(), "w");
    int ch;  while ((ch = std::fgetc(in)) != EOF) std::fputc(ch, out);
    std::fputs("\n", out);  std::fputs(extra, out);  std::fputs("\n", out);
    std::fclose(in);  std::fclose(out);
    return out_path;
}
static bool refused(const char* vehicle_extra, const char* sim_extra) {
    try {
        RunSetup::from_cfgs(Cfg(with_extra(CFG_PATH, "v", vehicle_extra)), Cfg(with_extra(SIM_SENSORS_PATH, "s", sim_extra)));
    } catch (const std::exception&) { return true; }
    return false;
}

int main() {
    std::puts("loop rate and simulator step from the files");
    Cfg vehicle(CFG_PATH), sim(SIM_SENSORS_PATH);
    RunSetup rs = RunSetup::from_cfgs(vehicle, sim);
    QuadParams qp = QuadParams::from_cfg(vehicle);
    std::printf("        (file: loop %.0f Hz, physics step %.4f s)\n", rs.loop_hz, rs.physics_dt);
    CHECK(rs.loop_hz == 400 && rs.physics_dt == 0.0005, "the shipped files say 400 Hz and 0.0005 s");

    { // the numbers really reach the simulator
        HalSim hal(qp, rs);
        hal.tick();
        std::printf("        (after one tick: time %llu us, tick length %llu us)\n", (unsigned long long)hal.now_us(), (unsigned long long)hal.period_us());
        CHECK(hal.period_us() == 2500 && hal.now_us() == 2500, "400 Hz gives a tick of 2500 microseconds");
        CHECK(hal.read_imu().gyro.x != 0, "the sensor noise from the file is switched on (a still drone reads a nonzero gyro)");
    }
    { // another rate in the file gives another tick length
        RunSetup r2 = RunSetup::from_cfgs(Cfg(with_extra(CFG_PATH, "v200", "loop.rate_hz = 200")), sim);
        HalSim hal(qp, r2);  hal.tick();
        CHECK(hal.period_us() == 5000 && hal.now_us() == 5000, "200 Hz in the file gives a tick of 5000 microseconds");
    }
    { // the flight code is not tied to 400 Hz: a roll step at 200 Hz still reaches the target
        RunSetup r2 = RunSetup::from_cfgs(Cfg(with_extra(CFG_PATH, "v200", "loop.rate_hz = 200")), sim);
        r2.sensors = SensorParams{};                                   // perfect sensors, like the attitude tests
        Params fp;  fp.hover_throttle = hover_throttle(vehicle);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
        fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;
        HalSim hal(qp, r2);
        hal.sim().set_motor_speed_to(fp.hover_throttle);  hal.sim().s.pos = {0, 0, -3.0};
        MotorCommand m;  for (auto& u : m.u) u = fp.hover_throttle;  hal.write_motors(m);
        Flight f(fp);
        for (int k = 0; k < 400; ++k) { f.set_attitude_target(fp.hover_throttle, 10 / R2D, 0, 0);  hal.tick();  f.step(hal); }   // 2 s at 200 Hz
        double roll = to_euler(hal.sim().s.q).roll * R2D;
        std::printf("        (roll after 2 s at 200 Hz: %.4f deg)\n", roll);
        CHECK(std::fabs(roll - 10) < 0.5, "at 200 Hz a 10 degree roll step still reaches 10 degrees (within 0.5)");
    }
    CHECK(refused("loop.rate_hz = 300", ""), "300 Hz with a 0.0005 s step is refused (6.67 steps per tick, not a whole number)");
    CHECK(refused("loop.rate_hz = 0", ""), "a loop rate of 0 is refused");
    CHECK(refused("loop.rate_hz = 5000", ""), "a loop rate of 5000 Hz is refused (above 2000)");
    CHECK(refused("", "sim.physics_dt_s = -0.001"), "a negative physics step is refused");
    CHECK(!refused("loop.rate_hz = 500", "sim.physics_dt_s = 0.0004"), "500 Hz with a 0.0004 s step is accepted (5 steps per tick)");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
