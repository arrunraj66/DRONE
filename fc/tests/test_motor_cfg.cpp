#include <cmath>
#include <cstdio>
#include "check.h"
#include "motor_params.h"

static bool near(double a, double b, double rel) { return std::fabs(a - b) <= rel * std::fabs(b); }

// Writes a small cfg file in /tmp so we can try a bad value.
static std::string write_tmp(const char* text) {
    std::string path = "/tmp/test_motor_cfg_tmp.cfg";
    FILE* f = std::fopen(path.c_str(), "w");  std::fputs(text, f);  std::fclose(f);
    return path;
}
static bool throws_for(const char* text) {
    try { motor_from_cfg(Cfg(write_tmp(text))); } catch (const std::exception&) { return true; }
    return false;
}

int main() {
    std::puts("motor config");
    MotorParams m = motor_from_cfg(Cfg(VEHICLE_CFG_PATH));
    Cfg old(DERIVED_CFG_PATH);                       // numbers made by the sizing calculator
    std::printf("        (kT file %.6e, kT calculator %.6e)\n", m.kT, old.num("kT_n_per_rad2_s2"));
    CHECK(near(m.w_max, old.num("motor_max_speed_rad_s"), 1e-4), "max speed matches the calculator (within 0.01 percent)");
    CHECK(near(m.kT,    old.num("kT_n_per_rad2_s2"),      1e-3), "kT matches the calculator (within 0.1 percent)");
    CHECK(near(m.kQ,    old.num("kQ_nm_per_rad2_s2"),     1e-3), "kQ matches the calculator (within 0.1 percent)");
    CHECK(near(m.tau,   old.num("motor_time_constant_s"), 1e-12), "time constant matches");
    CHECK(near(m.kT * m.w_max * m.w_max, 16.805, 1e-9), "thrust at full speed is the datasheet value, 16.805 N");
    CHECK(near(m.kT * (0.5 * m.w_max) * (0.5 * m.w_max), 0.25 * 16.805, 1e-9), "half speed gives a quarter of the thrust");

    const char* good = "motor.max_rpm=10000\nmotor.max_thrust_n=10\nmotor.torque_per_thrust_m=0.02\nmotor.time_constant_s=0.03\n";
    CHECK(!throws_for(good), "a good file is accepted");
    CHECK(throws_for("motor.max_rpm=0\nmotor.max_thrust_n=10\nmotor.torque_per_thrust_m=0.02\nmotor.time_constant_s=0.03\n"), "zero rpm is refused");
    CHECK(throws_for("motor.max_rpm=10000\nmotor.max_thrust_n=-5\nmotor.torque_per_thrust_m=0.02\nmotor.time_constant_s=0.03\n"), "negative thrust is refused");
    CHECK(throws_for("motor.max_rpm=10000\nmotor.max_thrust_n=10\nmotor.torque_per_thrust_m=0.02\n"), "a missing line is refused (no silent default)");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
