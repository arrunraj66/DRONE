// demo_sensors: a hovering drone, as seen by a noisy gyro and accelerometer. Run:  ./demo_sensors
#include <cstdio>
#include "hal_sim.h"

int main() {
    Cfg cfg("config/vehicle.cfg");
    QuadParams qp = QuadParams::from_cfg(cfg);
    const double uh = hover_throttle(cfg);

    Cfg sc("config/sim_sensors.cfg");               // how the simulated sensors misbehave (sim only)
    RunSetup rs = RunSetup::from_cfgs(cfg, sc);     // loop rate, physics step, noise, seed, IMU mounting
    HalSim hal(qp, rs);
    hal.sim().set_motor_speed_to(uh);
    MotorCommand m;  for (auto& u : m.u) u = uh;  hal.write_motors(m);

    std::puts("drone hovering perfectly still. TRUE values: gyro = 0 0 0, accel = 0 0 -9.807");
    std::puts("   time_us        gyro (rad/s)                   accel (m/s^2)");
    for (int i = 0; i < 8; ++i) {
        hal.tick();
        ImuSample s = hal.read_imu();
        std::printf("%10llu   %8.4f %8.4f %8.4f    %8.3f %8.3f %8.3f\n", (unsigned long long)s.t_us,
                    s.gyro.x, s.gyro.y, s.gyro.z, s.accel.x, s.accel.y, s.accel.z);
    }
    return 0;
}
