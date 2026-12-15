// vehicle_knobs.h: the few numbers a person wants to turn while looking at the drone (arm length, weight, fan speed, thrust, drag),
// and the rule that turns them into the full set of simulator numbers (QuadParams). No graphics, no files: the viewer menu and the tests both use it.
//
// Everything is measured from the FILE's drone ("the base"): a knob left alone gives back exactly the file's numbers.
//   arm:     motor positions are scaled about the centre (any layout keeps its shape), and the inertia grows as the frame model says
//            (frame.h), applied as a RATIO to the file's inertia, so a measured inertia in vehicle.cfg stays the starting point.
//   weight:  body.mass_kg, and the inertia follows through the same ratio.
//   rpm:     how fast the fan can turn. Same propeller, so thrust grows with rpm squared (the viewer does that when this line is changed).
//   thrust:  newtons of ONE motor at max rpm (kT = thrust / w_max^2). The torque-per-thrust ratio of the file is kept.
//   drag:    the three drag numbers of quadsim.h.
#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "cfg.h"
#include "frame.h"
#include "quadsim.h"

struct VehicleKnobs {
    double arm_m = 0.245, mass_kg = 1.248, max_rpm = 10000, max_thrust_n = 15;
    double drag_body_cda = 0, drag_rotor = 0, drag_rot = 0;
    double batt_cells = 0, batt_capacity_ah = 5, batt_resistance_ohm = 0.03, batt_watts_per_newton = 12;   // 0 cells = no pack

    // Keeps every number in a range where the simulator makes sense (the menu can step below zero).
    void sanitize() {
        arm_m = std::clamp(arm_m, 0.03, 2.0);
        mass_kg = std::max(mass_kg, 0.05);
        max_rpm = std::clamp(max_rpm, 1000.0, 60000.0);
        max_thrust_n = std::max(max_thrust_n, 0.5);
        drag_body_cda = std::max(drag_body_cda, 0.0);  drag_rotor = std::max(drag_rotor, 0.0);  drag_rot = std::max(drag_rot, 0.0);
        batt_cells = std::clamp(std::round(batt_cells), 0.0, 14.0);          // a pack has a whole number of cells
        batt_capacity_ah = std::clamp(batt_capacity_ah, 0.1, 100.0);
        batt_resistance_ohm = std::clamp(batt_resistance_ohm, 0.0, 1.0);
        batt_watts_per_newton = std::clamp(batt_watts_per_newton, 1.0, 100.0);
    }
};

// The knobs that describe the file's own drone.
inline VehicleKnobs knobs_from(const QuadParams& qp, const Cfg& c) {
    VehicleKnobs k;
    k.arm_m = std::hypot(qp.x[0], qp.y[0]);
    k.mass_kg = qp.mass;
    k.max_rpm = c.num("motor.max_rpm");
    k.max_thrust_n = c.num("motor.max_thrust_n");
    k.drag_body_cda = qp.drag_body_cda;  k.drag_rotor = qp.drag_rotor;  k.drag_rot = qp.drag_rot;
    if (qp.battery.cells > 0) {            // only take the pack from the file if the file actually fitted one
        k.batt_cells = qp.battery.cells;  k.batt_capacity_ah = qp.battery.capacity_ah;
        k.batt_resistance_ohm = qp.battery.resistance_ohm;  k.batt_watts_per_newton = qp.battery.watts_per_newton;
    }
    return k;
}

// The full simulator numbers for a set of knobs. Throws (with a plain message) when the knobs make no sense together.
inline QuadParams params_from(const VehicleKnobs& k, const QuadParams& base, const VehicleKnobs& base_k) {
    const double PI = 3.14159265358979;
    frame::Spec s0, s1;
    s0.arm_m = base_k.arm_m;  s0.mass_kg = base_k.mass_kg;
    s1.arm_m = k.arm_m;       s1.mass_kg = k.mass_kg;
    const frame::Layout L0 = frame::build_x(s0), L1 = frame::build_x(s1);     // refuses an arm or weight that is out of range
    QuadParams p = base;
    p.mass = k.mass_kg;
    const double grow = k.arm_m / base_k.arm_m;                                // 1 exactly when the arm was left alone
    for (int i = 0; i < 4; ++i) { p.x[i] = base.x[i] * grow;  p.y[i] = base.y[i] * grow; }
    p.inertia = {base.inertia.x * (L1.ixx / L0.ixx), base.inertia.y * (L1.iyy / L0.iyy), base.inertia.z * (L1.izz / L0.izz)};
    if (k.max_rpm != base_k.max_rpm || k.max_thrust_n != base_k.max_thrust_n) {   // only recompute the motor when a motor knob was turned
        p.w_max = k.max_rpm * 2 * PI / 60.0;
        p.kT = k.max_thrust_n / (p.w_max * p.w_max);
        p.kQ = p.kT * (base.kQ / base.kT);                                     // the file's twist per push is kept
    }
    p.drag_body_cda = k.drag_body_cda;  p.drag_rotor = k.drag_rotor;  p.drag_rot = k.drag_rot;
    p.battery.cells = k.batt_cells;      // 0 cells means no pack, and the drone flies as if it had endless power
    p.battery.capacity_ah = k.batt_capacity_ah;
    p.battery.resistance_ohm = k.batt_resistance_ohm;
    p.battery.watts_per_newton = k.batt_watts_per_newton;
    return p;
}
