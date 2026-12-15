// test_vehicle_knobs: arm, weight, fan speed, thrust and drag knobs -> simulator numbers. A knob left alone must give back the file's drone EXACTLY,
// each knob must move the numbers the way physics says, and the flight code must still fly every changed drone.
#include <cmath>
#include <cstdio>
#include "check.h"
#include "flight.h"
#include "lockstep.h"
#include "vehicle_knobs.h"

static const double R2D = 180.0 / 3.14159265358979;

// Hold a 10 degree roll for 4 s with the flight code of the file, on a changed drone. Returns {peak, end} roll in degrees.
static std::pair<double, double> roll_step(const QuadParams& qp) {
    Params fp;  fp.hover_throttle = hover_throttle(qp);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);  fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;
    HalSim hal(qp, 400, 0.0005);
    hal.sim().set_motor_speed_to(fp.hover_throttle);  hal.sim().s.pos = {0, 0, -3.0};
    MotorCommand m;  for (auto& u : m.u) u = fp.hover_throttle;  hal.write_motors(m);
    Flight f(fp);
    double peak = 0, end = 0;
    for (int k = 0; k < 1600; ++k) {
        f.set_attitude_target(fp.hover_throttle, 10 / R2D, 0, 0);
        hal.tick();  f.step(hal);
        end = to_euler(hal.sim().s.q).roll * R2D;  peak = std::fmax(peak, std::fabs(end));
    }
    return {peak, end};
}

int main() {
    std::puts("vehicle knobs");
    Cfg cfg(CFG_PATH);
    const QuadParams base = QuadParams::from_cfg(cfg);
    const VehicleKnobs k0 = knobs_from(base, cfg);

    { // 1) untouched knobs give back the file's drone exactly
        const QuadParams p = params_from(k0, base, k0);
        bool same = p.mass == base.mass && p.kT == base.kT && p.kQ == base.kQ && p.w_max == base.w_max && p.tau == base.tau
                 && p.inertia.x == base.inertia.x && p.inertia.y == base.inertia.y && p.inertia.z == base.inertia.z
                 && p.drag_body_cda == base.drag_body_cda && p.drag_rotor == base.drag_rotor && p.drag_rot == base.drag_rot;
        for (int i = 0; i < 4; ++i) same = same && p.x[i] == base.x[i] && p.y[i] == base.y[i] && p.spin[i] == base.spin[i];
        std::printf("        (arm %.4f m, weight %.3f kg, %.0f rpm, %.2f N per motor)\n", k0.arm_m, k0.mass_kg, k0.max_rpm, k0.max_thrust_n);
        CHECK(same, "knobs left alone give exactly the numbers of vehicle.cfg");
    }
    { // 2) weight: hover throttle grows with the square root of the weight; the inertia follows the frame model
        VehicleKnobs k = k0;  k.mass_kg = 1.5;
        const QuadParams p = params_from(k, base, k0);
        CHECK(std::fabs(hover_throttle(p) / hover_throttle(base) - std::sqrt(1.5 / k0.mass_kg)) < 1e-9, "hover throttle goes up with the square root of the weight");
        frame::Spec a, b;  a.arm_m = b.arm_m = k0.arm_m;  a.mass_kg = k0.mass_kg;  b.mass_kg = 1.5;
        CHECK(std::fabs(p.inertia.x / base.inertia.x - frame::build_x(b).ixx / frame::build_x(a).ixx) < 1e-12 && p.inertia.x > base.inertia.x, "the roll inertia grows as the frame model says (a ratio on the file's number)");
    }
    { // 3) arm: motors move out in proportion, hover is unchanged, the body is harder to turn
        VehicleKnobs k = k0;  k.arm_m = 1.5 * k0.arm_m;
        const QuadParams p = params_from(k, base, k0);
        CHECK(std::fabs(p.x[2] - 1.5 * base.x[2]) < 1e-12 && std::fabs(p.y[2] - 1.5 * base.y[2]) < 1e-12 && std::fabs(std::hypot(p.x[0], p.y[0]) - k.arm_m) < 1e-12, "every motor moves out by the same factor (the layout keeps its shape)");
        CHECK(hover_throttle(p) == hover_throttle(base) && p.inertia.x > base.inertia.x && p.inertia.z > base.inertia.z, "hover throttle does not change, the inertia does");
    }
    { // 4) thrust: twice the thrust per motor -> hover throttle falls by sqrt(2). Fan speed with the same propeller: thrust follows rpm squared, kT stays
        VehicleKnobs k = k0;  k.max_thrust_n = 2 * k0.max_thrust_n;
        CHECK(std::fabs(hover_throttle(params_from(k, base, k0)) / hover_throttle(base) - 1 / std::sqrt(2.0)) < 1e-9, "twice the thrust: hover throttle is 1/sqrt(2) of before");
        k = k0;  k.max_rpm = 1.5 * k0.max_rpm;  k.max_thrust_n = k0.max_thrust_n * 1.5 * 1.5;
        const QuadParams p = params_from(k, base, k0);
        CHECK(std::fabs(p.kT - base.kT) < 1e-15 && std::fabs(p.w_max / base.w_max - 1.5) < 1e-12 && std::fabs(p.kQ / p.kT - base.kQ / base.kT) < 1e-12, "faster fan, same propeller: kT is unchanged, the top speed is 1.5 times, torque per thrust is kept");
    }
    { // 5) drag knobs reach the simulator numbers; nonsense is refused or clamped
        VehicleKnobs k = k0;  k.drag_body_cda = 0.05;  k.drag_rotor = 0.3;  k.drag_rot = 0.004;
        const QuadParams p = params_from(k, base, k0);
        CHECK(p.drag_body_cda == 0.05 && p.drag_rotor == 0.3 && p.drag_rot == 0.004, "the three drag knobs arrive");
        k = k0;  k.arm_m = 0;  bool refused = false;
        try { params_from(k, base, k0); } catch (const std::exception&) { refused = true; }
        CHECK(refused, "an arm of 0 is refused");
        k = k0;  k.arm_m = -1;  k.mass_kg = -3;  k.max_rpm = 5;  k.max_thrust_n = -2;  k.drag_body_cda = -1;  k.sanitize();
        CHECK(k.arm_m == 0.03 && k.mass_kg == 0.05 && k.max_rpm == 1000 && k.max_thrust_n == 0.5 && k.drag_body_cda == 0, "sanitize pulls silly numbers back into range");
    }
    { // 6) the flight code of the file still flies the changed drones: a 10 degree roll settles with little overshoot
        struct Case { const char* name; double arm, mass, rpm_scale; };
        const Case cases[] = {{"heavy and long (2.2 kg, arm 0.40)", 0.40, 2.2, 1.0}, {"light (0.6 kg)", 0.245, 0.6, 1.0}, {"short arm (0.12 m)", 0.12, 1.248, 1.0},
                              {"long arm (0.50 m)", 0.50, 1.248, 1.0}, {"fan 1.5 times faster", 0.245, 1.248, 1.5}, {"fan 0.7 times slower", 0.245, 1.248, 0.7}};
        for (const Case& c : cases) {
            VehicleKnobs k = k0;  k.arm_m = c.arm;  k.mass_kg = c.mass;  k.max_rpm = k0.max_rpm * c.rpm_scale;  k.max_thrust_n = k0.max_thrust_n * c.rpm_scale * c.rpm_scale;
            const auto r = roll_step(params_from(k, base, k0));
            std::printf("        (%s: peak %.2f deg, after 4 s %.3f deg)\n", c.name, r.first, r.second);
            CHECK(r.first < 10.6 && std::fabs(r.second - 10) < 0.05, (std::string(c.name) + ": roll +10 deg reached, overshoot under 0.6 deg").c_str());
        }
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
