// vehicle_check.h: sanity checks on the numbers in vehicle.cfg, BEFORE anything flies.
// Each number can look fine alone and still be impossible together (a motor that cannot lift the drone, inertias
// that no real body has, grams typed where kilograms belong). Errors = do not fly. Warnings = look again.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "cfg.h"

struct CheckReport {
    std::vector<std::string> errors, warnings;
    bool ok() const { return errors.empty(); }
};

inline CheckReport check_vehicle(const Cfg& c) {
    CheckReport r;
    auto err  = [&](const std::string& s) { r.errors.push_back(s); };
    auto warn = [&](const std::string& s) { r.warnings.push_back(s); };
    auto fmt  = [](double v) { char b[40]; std::snprintf(b, sizeof b, "%.3g", v); return std::string(b); };
    const double G = 9.80665;

    for (const auto& k : c.duplicates()) err("the key '" + k + "' appears more than once (the last line wins): remove the extra line");

    // ---- can it fly at all? ----
    const double m = c.num("body.mass_kg"), tmax = c.num("motor.max_thrust_n");
    const double weight = m * G, ratio = 4 * tmax / weight;
    if (m < 0.05 || m > 20) warn("body.mass_kg is " + fmt(m) + ": is that really kilograms (not grams)?");
    if (ratio < 1.0) err("four motors give " + fmt(4 * tmax) + " N at full throttle but the drone weighs " + fmt(weight) + " N: it cannot lift off");
    else {
        if (ratio < 1.5) warn("thrust-to-weight is only " + fmt(ratio) + ": very little reserve (typical 2 or more)");
        const double hover = std::sqrt(1.0 / ratio);                    // motor speed is proportional to throttle
        if (hover > 0.7) warn("hover needs " + fmt(hover * 100) + " % throttle: little reserve to climb or recover");
        if (hover < 0.2) warn("hover needs only " + fmt(hover * 100) + " % throttle: the drone is very over-powered and will feel touchy");
    }

    // ---- motor numbers ----
    const double rpm = c.num("motor.max_rpm"), q = c.num("motor.torque_per_thrust_m"), tau = c.num("motor.time_constant_s");
    if (rpm < 2000 || rpm > 40000) warn("motor.max_rpm is " + fmt(rpm) + ": check a digit (small drones run about 5000 to 30000)");
    if (q < 0.005 || q > 0.05)     warn("motor.torque_per_thrust_m is " + fmt(q) + ": usual propellers give about 0.01 to 0.03");
    if (tau < 0.005 || tau > 0.1)  warn("motor.time_constant_s is " + fmt(tau) + ": usual small motors are about 0.01 to 0.06 s");

    // ---- body inertia: what every real body obeys (no side can be bigger than the other two added together) ----
    const double ix = c.num("body.inertia_x_kgm2"), iy = c.num("body.inertia_y_kgm2"), iz = c.num("body.inertia_z_kgm2");
    if (!(ix > 0 && iy > 0 && iz > 0)) err("the three inertias must be above zero");
    else if (ix + iy < iz || ix + iz < iy || iy + iz < ix)
        err("the inertias (" + fmt(ix) + ", " + fmt(iy) + ", " + fmt(iz) + ") are impossible: no real body has one inertia larger than the other two added together");

    // ---- where the motors sit ----
    double x[4], y[4], spin_sum = 0, rmax = 0, cx = 0, cy = 0;
    for (int i = 0; i < 4; ++i) {
        const std::string p = "motor" + std::to_string(i) + ".";
        x[i] = c.num(p + "x_m");  y[i] = c.num(p + "y_m");
        const double s = c.num(p + "spin");
        if (s != 1 && s != -1) err(p + "spin must be +1 or -1");
        spin_sum += s;  cx += x[i] / 4;  cy += y[i] / 4;
        rmax = std::max(rmax, std::hypot(x[i], y[i]));
    }
    if (spin_sum != 0) err("the spins add up to " + fmt(spin_sum) + ": two propellers must turn each way or the drone spins around itself");
    for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j)
        if (std::hypot(x[i] - x[j], y[i] - y[j]) < 0.01) err("motor" + std::to_string(i) + " and motor" + std::to_string(j) + " sit less than 1 cm apart");
    auto same_side = [&](const double* v) { return std::all_of(v, v + 4, [](double a) { return a > 0; }) || std::all_of(v, v + 4, [](double a) { return a < 0; }); };
    if (same_side(x)) err("all four motors are on one side in x: the drone cannot control its pitch");
    if (same_side(y)) err("all four motors are on one side in y: the drone cannot control its roll");
    if (rmax > 0 && std::hypot(cx, cy) > 0.1 * rmax) warn("the motors are not centred around the centre of mass (middle at x " + fmt(cx) + ", y " + fmt(cy) + " m): is that on purpose?");
    if (ix > 0 && iy > 0 && iz > 0 && rmax > 0 && std::max({ix, iy, iz}) > m * rmax * rmax)
        warn("an inertia is larger than ALL the mass sitting at the farthest motor: check the units of the inertias (kg*m^2)");

    // ---- air drag (optional lines) ----
    for (const char* k : {"drag.body_cda_m2", "drag.rotor_n_per_ms", "drag.rot_nms_per_rad"})
        if (c.has(k) && c.num(k) < 0) err(std::string(k) + " is negative: drag always works against the motion");
    if (c.has("drag.body_cda_m2") && c.num("drag.body_cda_m2") > 1.0) warn("drag.body_cda_m2 is " + fmt(c.num("drag.body_cda_m2")) + " m^2: that is a very big drone (a small quad is about 0.01 to 0.1)");

    // ---- the battery (optional lines) ----
    for (const char* k : {"battery.cells", "battery.capacity_ah", "battery.resistance_ohm", "battery.watts_per_newton"})
        if (c.has(k) && c.num(k) < 0) err(std::string(k) + " cannot be negative");
    if (c.has("battery.cells")) {
        const double n = c.num("battery.cells");
        if (n > 0 && n != std::floor(n)) err("battery.cells is " + fmt(n) + ": a pack has a whole number of cells");
        if (n > 14) warn("battery.cells is " + fmt(n) + ": that is a very big pack for a small drone");
    }
    if (c.has("battery.resistance_ohm") && c.num("battery.resistance_ohm") > 0.5)
        warn("battery.resistance_ohm is " + fmt(c.num("battery.resistance_ohm")) + " ohm: a healthy pack is more like 0.01 to 0.1");

    // ---- the propeller as a disc (optional line) ----
    if (c.has("prop.diameter_m")) {
        const double d = c.num("prop.diameter_m");
        if (d < 0) err("prop.diameter_m is negative");
        else if (d > 0 && d < 0.03) warn("prop.diameter_m is " + fmt(d) + " m: that is under 3 cm, did you type inches?");
        else if (d > 1.5) warn("prop.diameter_m is " + fmt(d) + " m: that is a very big propeller");
        if (rmax > 0 && d > 0 && d / 2 > rmax * 1.2) warn("the propellers (" + fmt(d) + " m across) would hit each other on arms of " + fmt(rmax) + " m");
    }
    if (c.has("prop.inertia_kgm2")) {
        const double j = c.num("prop.inertia_kgm2");
        if (j < 0) err("prop.inertia_kgm2 is negative");
        else if (j > 0.01) warn("prop.inertia_kgm2 is " + fmt(j) + ": a 10 inch propeller is nearer 0.0001 kg m^2");
    }

    // ---- the ground and the feet (optional lines) ----
    for (const char* k : {"ground.leg_drop_m", "ground.spring_n_per_m", "ground.damp_n_per_ms", "ground.friction"})
        if (c.has(k) && c.num(k) < 0) err(std::string(k) + " is negative: the ground pushes up and the feet grip, neither can be below zero");
    if (c.has("ground.leg_drop_m") && c.num("ground.leg_drop_m") > 1.0) warn("ground.leg_drop_m is " + fmt(c.num("ground.leg_drop_m")) + " m: that is a very tall undercarriage (0.05 to 0.3 is usual)");
    if (c.has("ground.friction") && c.num("ground.friction") > 2.0) warn("ground.friction is " + fmt(c.num("ground.friction")) + ": feet do not usually grip harder than about 1");

    // ---- chip mounts: boards are almost always turned by multiples of 90 degrees ----
    for (const char* k : {"imu.mount_roll_deg", "imu.mount_pitch_deg", "imu.mount_yaw_deg", "mag.mount_roll_deg", "mag.mount_pitch_deg", "mag.mount_yaw_deg"}) {
        const double a = c.num(k);
        if (std::fabs(std::remainder(a, 90.0)) > 1e-9) warn(std::string(k) + " is " + fmt(a) + ": usually a chip is turned by 0, 90, 180 or 270 degrees");
    }
    return r;
}
