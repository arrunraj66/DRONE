#include <cmath>
#include <cstdio>
#include "cfg.h"
int main(int argc, char** argv) {
    Cfg c(argc > 1 ? argv[1] : "config/vehicle.cfg");
    const double PI = 3.14159265358979;
    double rpm    = c.num("motor.max_rpm");
    double thrust = c.num("motor.max_thrust_n");
    double w_max  = rpm * 2 * PI / 60.0;                 // rpm -> radians per second
    double kT     = thrust / (w_max * w_max);            // thrust = kT * w^2   ->  kT = thrust / w^2
    double kQ     = kT * c.num("motor.torque_per_thrust_m");   // torque = kQ * w^2
    std::printf("w_max = %.2f rad/s\nkT    = %.6e\nkQ    = %.6e\n", w_max, kT, kQ);
    std::printf("thrust at 50%% speed = %.3f N\n", kT * (0.5 * w_max) * (0.5 * w_max));
}
