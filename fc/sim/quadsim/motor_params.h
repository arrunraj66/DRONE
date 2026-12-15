// motor_params.h: the motor numbers as a person types them (rpm, newtons) turned into the numbers the physics uses.
#pragma once
#include <cmath>
#include <stdexcept>
#include "cfg.h"

struct MotorParams {
    double w_max;      // fastest speed, rad/s
    double kT;         // thrust  = kT * w^2   (N per (rad/s)^2)
    double kQ;         // torque  = kQ * w^2   (N*m per (rad/s)^2)
    double tau;        // time constant, s
};

inline MotorParams motor_from_cfg(const Cfg& c) {
    const double PI = 3.14159265358979;
    const double rpm = c.num("motor.max_rpm"), thrust = c.num("motor.max_thrust_n");
    const double tq  = c.num("motor.torque_per_thrust_m"), tau = c.num("motor.time_constant_s");
    if (!(rpm > 0))    throw std::runtime_error("motor.max_rpm must be above 0");
    if (!(thrust > 0)) throw std::runtime_error("motor.max_thrust_n must be above 0");
    if (!(tq > 0))     throw std::runtime_error("motor.torque_per_thrust_m must be above 0");
    if (!(tau > 0))    throw std::runtime_error("motor.time_constant_s must be above 0");
    MotorParams m;
    m.w_max = rpm * 2 * PI / 60.0;
    m.kT    = thrust / (m.w_max * m.w_max);
    m.kQ    = m.kT * tq;
    m.tau   = tau;
    return m;
}
