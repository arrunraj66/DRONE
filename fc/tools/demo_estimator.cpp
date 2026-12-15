// demo_estimator: two experiments with the attitude estimator. Run:  ./demo_estimator
#include <cstdio>
#include "flight.h"
#include "lockstep.h"

static const double R2D = 180.0 / 3.14159265358979;

int main() {
    Cfg cfg("config/vehicle.cfg");
    QuadParams qp = QuadParams::from_cfg(cfg);
    Params fp;  fp.hover_throttle = hover_throttle(cfg);

    // ---- Experiment 1: the filter walks from a wrong start to the truth (perfect sensors, drone level) ----
    std::puts("Experiment 1: estimator starts 30 degrees wrong; drone is really level");
    std::puts("  time(s)  estimated roll(deg)");
    {
        HalSim hal(qp, 400, 0.0005);                        // perfect sensors
        hal.sim().set_motor_speed_to(fp.hover_throttle);  hal.sim().s.pos = {0, 0, -1.0};
        MotorCommand m;  for (auto& u : m.u) u = fp.hover_throttle;  hal.write_motors(m);
        AttitudeEstimator est;  est.set_attitude(from_euler(30 / R2D, 0, 0));
        for (int k = 1; k <= 2400; ++k) {                   // 6 s
            hal.tick();  est.update(hal.read_imu());
            if (k % 200 == 0) std::printf("  %5.1f    %6.2f\n", k * 0.0025, to_euler(est.attitude()).roll * R2D);
        }
    }

    // ---- Experiment 2: a drone that is really tilting and accelerating sideways ----
    std::puts("\nExperiment 2: a tilted drone that is accelerating (no hand holding it). Perfect sensors.");
    std::puts("  time(s)  TRUE roll   ESTIMATED roll   (degrees)");
    {
        HalSim hal(qp, 400, 0.0005);
        const double uh = fp.hover_throttle;
        hal.sim().set_motor_speed_to(uh);  hal.sim().s.pos = {0, 0, -3.0};
        AttitudeEstimator est;
        for (int k = 1; k <= 400; ++k) {                    // 1 s
            MotorCommand m;
            double push = (k < 40) ? 0.01 : 0.0;           // a brief 1 percent push for 0.1 s, then plain hover throttle again
            m.u = {uh + push, uh - push, uh - push, uh + push};
            hal.write_motors(m);
            hal.tick();  est.update(hal.read_imu());
            if (k % 40 == 0) std::printf("  %5.2f    %7.2f    %7.2f\n", k * 0.0025,
                                         to_euler(hal.sim().s.q).roll * R2D, to_euler(est.attitude()).roll * R2D);
        }
    }
    return 0;
}
