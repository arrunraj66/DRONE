// hitl_fly PORT: an automatic test flight through the board, without the viewer: arm, take off to 3 m, hold, land.
#include <cmath>
#include <cstdio>
#include "hitl_host.h"
#include "run_setup.h"

int main(int argc, char** argv) {
    if (argc < 2) { std::printf("use: hitl_fly /dev/ttyACM0\n");  return 2; }
    Cfg cfg(CFG_PATH), sim(SIM_CFG_PATH);
    const QuadParams qp = QuadParams::from_vehicle_cfg(cfg);
    RunSetup rs = RunSetup::from_cfgs(cfg, sim);  rs.sensors = SensorParams{};      // clean IMU, like the viewer
    Params p;  p.hover_throttle = hover_throttle(qp, 3.0);  p.mixer = make_mixer(qp.x, qp.y, qp.spin);  p.mag_mount = rs.mag_mount;
    p.est.tilt_gain = 0;  p.est.bias_gain = 0;  p.start_armed = false;  p.idle_until_takeoff = true;  p.takeoff_climb = 0.5;
    HalSim hal(qp, rs);
    const double rest = qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k);
    hal.sim().s.pos = {0, 0, -rest};  hal.sim().set_motor_speed_to(0);
    Flight shadow(p);                                    // only used to say what we want, like the viewer does
    HitlHost host;
    if (!host.connect(argv[1], p)) { std::printf("%s\n", host.error.c_str());  return 1; }
    const auto start = std::chrono::steady_clock::now();
    double top = 0, worst_tilt = 0;  uint32_t slowest = 0;
    const int N = 400 * 25;
    for (int k = 0; k < N; ++k) {
        if (k == 400) shadow.arm();
        if (k == 800) shadow.takeoff_to(3.0);
        if (k == 400 * 14) shadow.land();
        shadow.set_attitude_target(p.hover_throttle, 0, 0, 0);
        hal.tick();  shadow.step(hal);
        if (!host.step(hal, shadow, p.hover_throttle, 0, 0, 0)) { if (!host.connected()) { std::printf("%s\n", host.error.c_str());  return 1; } }
        const double h = -hal.sim().s.pos.z - rest;  top = std::max(top, h);
        worst_tilt = std::max(worst_tilt, std::fabs((double)host.act.roll) + std::fabs((double)host.act.pitch));
        slowest = std::max(slowest, host.act.cycles);
        if (k % 800 == 0) std::printf("t %4.1f s  height %.2f m  board: %s motors %.2f %.2f %.2f %.2f\n", k / 400.0, h,
                                      host.act.armed ? (host.act.waiting ? "idle " : "ARMED") : "safe ", host.act.motor[0], host.act.motor[1], host.act.motor[2], host.act.motor[3]);
    }
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::printf("\ntop height %.2f m, biggest tilt %.1f deg, end height %.2f m\n", top, worst_tilt * 57.3, -hal.sim().s.pos.z - rest);
    std::printf("round trip %.2f ms, 25 s of flight took %.1f s, slowest board step %u cycles (%.0f us at 64 MHz), bad frames %u\n",
                host.round_ms, wall, slowest, slowest / 64.0, host.act.bad);
    return 0;
}
