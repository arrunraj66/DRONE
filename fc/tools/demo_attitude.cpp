// demo_attitude: ask the drone to tilt 10 degrees to the right, hold it, then come back level.
//   ./demo_attitude              normal estimator (gyro + accelerometer)
//   ./demo_attitude gyro-only    estimator that trusts only the gyro (perfect sensors, so this is accurate)
#include <cstdio>
#include <cstring>
#include "flight.h"
#include "lockstep.h"

static const double R2D = 180.0 / 3.14159265358979;

int main(int argc, char** argv) {
    Cfg cfg(CFG_PATH);
    QuadParams qp = QuadParams::from_cfg(cfg);
    Params fp;  fp.hover_throttle = hover_throttle(cfg);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    bool gyro_only = argc > 1 && std::strcmp(argv[1], "gyro-only") == 0;
    if (gyro_only) { fp.est.tilt_gain = 0;  fp.est.bias_gain = 0; }

    HalSim hal(qp, 400, 0.0005);                                // perfect sensors, to see the loop by itself
    hal.sim().set_motor_speed_to(fp.hover_throttle);  hal.sim().s.pos = {0, 0, -3.0};
    MotorCommand m;  for (auto& u : m.u) u = fp.hover_throttle;  hal.write_motors(m);
    Flight f(fp);

    std::printf("estimator: %s\n", gyro_only ? "gyro only" : "gyro + accelerometer (normal)");
    std::puts("target roll: 0 deg until 0.5 s, then 10 deg until 2.0 s, then 0 deg again");
    std::puts("  time(s)  target(deg)  TRUE roll(deg)  ESTIMATED roll(deg)");
    for (int k = 1; k <= 1600; ++k) {                           // 4 s
        double t = k * 0.0025;
        double target = (t >= 0.5 && t < 2.0) ? 10.0 / R2D : 0.0;
        f.set_attitude_target(fp.hover_throttle, target, 0, 0);
        hal.tick();  f.step(hal);
        if (k % 80 == 0)                                        // every 0.2 s
            std::printf("  %5.2f    %6.1f       %7.2f           %7.2f\n", t, target * R2D,
                        to_euler(hal.sim().s.q).roll * R2D, to_euler(f.estimator().attitude()).roll * R2D);
    }
}
