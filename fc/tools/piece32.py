#!/usr/bin/env python3
# piece 32: a real propeller. Thrust now comes from momentum disc theory instead of kT * w^2 alone, so it
# falls when the drone climbs (the air is already moving into the propeller) and falls with the thinner air
# higher up. One new number in the file: the propeller diameter. No diameter = the old model, unchanged.
# Safe: changes nothing unless every old text is found exactly once.
import sys, shutil
def patch(path, edits, tag="bak_piece32", done_mark=None):
    s = open(path).read()
    if done_mark and done_mark in s:
        print(path, ": already applied, skipped"); return
    for old, new in edits:
        n = s.count(old)
        if n != 1:
            print(path, ": expected 1 match, found", n, "for:", old[:60].replace("\n", " ")); sys.exit(1)
    for old, new in edits: s = s.replace(old, new)
    shutil.copy(path, path + "." + tag)
    open(path, "w").write(s)
    print(path, ": patched (backup", path + "." + tag + ")")

patch("libs/atmosphere.h", [
 ("// The opposite: height (m) above the place where the pressure is p0, given a measured pressure p (Pa).\n",
  "constexpr double GAS_CONSTANT_AIR = 287.0528;   // J per kg per kelvin, for dry air\n"
  "// How heavy the air is (kg per m^3) at a height h (m). At sea level this gives 1.225, the usual number.\n"
  "// It comes straight from the gas law: density = pressure / (gas constant x temperature), and up there the\n"
  "// air is both thinner AND colder.\n"
  "inline double density_at(double h_m) {\n"
  "    const double temperature_k = SEA_LEVEL_K - LAPSE_K_PER_M * h_m;\n"
  "    return pressure_at(h_m) / (GAS_CONSTANT_AIR * temperature_k);\n"
  "}\n"
  "// The opposite: height (m) above the place where the pressure is p0, given a measured pressure p (Pa).\n"),
], done_mark="density_at")

patch("sim/quadsim/quadsim.h", [
 ("    // The ground (all default to 0 = no ground at all, so older files fall straight through):\n",
  "    // The propeller as a disc (0 = off: thrust is kT * w^2 and nothing else, exactly as before piece 32):\n"
  "    double prop_area_m2  = 0;              // the circle one propeller sweeps, m^2 (pi x radius^2)\n"
  "    // The ground (all default to 0 = no ground at all, so older files fall straight through):\n"),
], done_mark="prop_area_m2")

patch("sim/quadsim/quadsim.cpp", [
 ('#include "motor_params.h"\n', '#include "atmosphere.h"\n#include "motor_params.h"\n'),
 ('    if (c.has("ground.friction"))      p.ground_mu     = c.num("ground.friction");\n',
  '    if (c.has("ground.friction"))      p.ground_mu     = c.num("ground.friction");\n'
  '    if (c.has("prop.diameter_m")) {                                              // optional: no diameter = the old thrust model\n'
  '        const double d = c.num("prop.diameter_m");\n'
  '        if (d < 0) throw std::runtime_error("prop.diameter_m cannot be negative");\n'
  '        p.prop_area_m2 = 3.14159265358979 * (d / 2) * (d / 2);\n'
  '    }\n'),
 ("    Vec3 force_body{0, 0, 0}, torque{0, 0, 0};\n"
  "    for (int i = 0; i < 4; ++i) {\n"
  "        double w2 = s.motor_w[i] * s.motor_w[i];\n"
  "        double T = p.kT * w2;                                   // thrust of motor i, pushes UP = -z body\n",
  "    Vec3 force_body{0, 0, 0}, torque{0, 0, 0};\n"
  "    // The propeller as a disc (piece 32). A propeller works by throwing air downwards. The push it gives is\n"
  "    //      thrust = 1/2 x air density x disc area x (speed of the air leaving - speed of the air arriving)^2 undone,\n"
  "    // which works out as   thrust = 1/2 rho A (v_out^2 - v_in^2).  Writing v_out in terms of the motor speed\n"
  "    // (the two must agree when the drone is standing still at sea level) turns the whole thing into\n"
  "    //      thrust = (rho / rho at sea level) x kT x w^2   -   1/2 x rho x A x v_in^2\n"
  "    // so the familiar kT w^2 is simply the first part with still air at sea level. v_in is how fast THIS\n"
  "    // propeller is climbing through the air: a climbing propeller meets air that is already coming at it, so\n"
  "    // it can throw it down less hard, and it pushes less. That is what caps a drone's climb rate.\n"
  "    const bool disc = p.prop_area_m2 > 0;\n"
  "    static const double RHO0 = atmosphere::density_at(0.0);   // 1.225, worked out the SAME way as density_at, so that\n"
  "                                                              // at sea level the new formula gives exactly the old one\n"
  "    const double rho = disc ? atmosphere::density_at(-s.pos.z) : AIR_DENSITY;\n"
  "    const Vec3 v_body_air = disc ? rotate_inverse(s.q, s.vel) : Vec3{0, 0, 0};\n"
  "    for (int i = 0; i < 4; ++i) {\n"
  "        double w2 = s.motor_w[i] * s.motor_w[i];\n"
  "        double T = p.kT * w2;                                   // thrust of motor i, pushes UP = -z body\n"
  "        if (disc) {\n"
  "            const Vec3 arm{p.x[i], p.y[i], 0};\n"
  "            const double climb = -(v_body_air + cross(s.omega, arm)).z;      // how fast this propeller goes UP through the air\n"
  "            const double v_in = std::max(0.0, climb);\n"
  "            T = (rho / RHO0) * T - 0.5 * rho * p.prop_area_m2 * v_in * v_in;\n"
  "            if (T < 0) T = 0;                                   // a propeller cannot pull the drone down\n"
  "        }\n"),
], done_mark="prop_area_m2 > 0")

patch("libs/vehicle_check.h", [
 ('    // ---- the ground and the feet (optional lines) ----\n',
  '    // ---- the propeller as a disc (optional line) ----\n'
  '    if (c.has("prop.diameter_m")) {\n'
  '        const double d = c.num("prop.diameter_m");\n'
  '        if (d < 0) err("prop.diameter_m is negative");\n'
  '        else if (d > 0 && d < 0.03) warn("prop.diameter_m is " + fmt(d) + " m: that is under 3 cm, did you type inches?");\n'
  '        else if (d > 1.5) warn("prop.diameter_m is " + fmt(d) + " m: that is a very big propeller");\n'
  '        if (rmax > 0 && d > 0 && d / 2 > rmax * 1.2) warn("the propellers (" + fmt(d) + " m across) would hit each other on arms of " + fmt(rmax) + " m");\n'
  '    }\n'
  '\n'
  '    // ---- the ground and the feet (optional lines) ----\n'),
], done_mark="prop.diameter_m")

patch("config/vehicle.cfg", [
 ("# Piece 31: the ground.",
  "# Piece 32: the propeller as a disc. Optional. Without this line thrust is kT x w^2 and nothing else:\n"
  "# no loss when climbing, and the same push at any height. With it, thrust falls as the drone climbs and\n"
  "# falls again in the thinner air higher up. The X500 ships with 10 inch propellers = 0.254 m.\n"
  "prop.diameter_m          = 0.254       # how wide one propeller is, metres (10 inch = 0.254, 7 inch = 0.178)\n"
  "\n"
  "# Piece 31: the ground."),
], done_mark="prop.diameter_m")

patch("CMakeLists.txt", [
 ("quad_test(test_ground quadsim)", "quad_test(test_ground quadsim)\nquad_test(test_prop quadsim)"),
], done_mark="test_prop")

# --- hover throttle now knows how high up it is ---------------------------------------------------------
# With real propellers the air is thinner higher up, so the throttle that holds a hover at sea level does not
# hold one at 3000 m. hover_throttle() takes an optional height and works out the right number for it.
patch("sim/quadsim/quadsim.h", [
 ("// The throttle (0..1) at which the four motors together lift exactly the weight. Motor speed is proportional to throttle.\ndouble hover_throttle(const QuadParams& p);\n",
  "// The throttle (0..1) at which the four motors together lift exactly the weight. Motor speed is proportional to throttle.\n"
  "// height_m matters only when the file gives a propeller diameter: the air up there is thinner, so it takes more throttle.\n"
  "double hover_throttle(const QuadParams& p, double height_m = 0);\n"),
 ("double hover_throttle(const Cfg& c);", "double hover_throttle(const Cfg& c, double height_m = 0);"),
], done_mark="height_m = 0")

patch("sim/quadsim/quadsim.cpp", [
 ("double hover_throttle(const QuadParams& p) {\n"
  "    const double G = 9.80665;\n"
  "    return std::sqrt(p.mass * G / (4.0 * p.kT)) / p.w_max;       // 4 * kT * (u * w_max)^2 = m * g\n"
  "}\n",
  "double hover_throttle(const QuadParams& p, double height_m) {\n"
  "    const double G = 9.80665;\n"
  "    double kT = p.kT;\n"
  "    if (p.prop_area_m2 > 0) {                                    // thinner air up there: the same motor speed pushes less\n"
  "        const double rho0 = atmosphere::density_at(0.0);\n"
  "        kT *= atmosphere::density_at(height_m) / rho0;\n"
  "    }\n"
  "    return std::sqrt(p.mass * G / (4.0 * kT)) / p.w_max;         // 4 * kT * (u * w_max)^2 = m * g\n"
  "}\n"),
 ("double hover_throttle(const Cfg& c) {\n"
  '    if (c.has("hover_throttle")) return c.num("hover_throttle");   // old calculator file\n'
  "    return hover_throttle(QuadParams::from_cfg(c));\n",
  "double hover_throttle(const Cfg& c, double height_m) {\n"
  '    if (c.has("hover_throttle")) return c.num("hover_throttle");   // old calculator file\n'
  "    return hover_throttle(QuadParams::from_cfg(c), height_m);\n"),
], done_mark="double height_m")

# Two tests hover at a set height. They now ask for the throttle that holds a hover AT that height.
patch("tests/test_lockstep.cpp", [
 ("    Params fp;  fp.hover_throttle = hover_throttle(cfg);",
  "    Params fp;  fp.hover_throttle = hover_throttle(cfg, 1.0);   // this test hovers at 1 m (piece 32: the air matters)"),
], done_mark="hover_throttle(cfg, 1.0)")
patch("tests/test_vehicle_cfg.cpp", [
 ("    double hv = hover_throttle(a);",
  "    double hv = hover_throttle(a, 3.0);                         // this test hovers at 3 m (piece 32: the air matters)"),
], done_mark="hover_throttle(a, 3.0)")

# test_control spins the drone at 2 rad/s in FREE SPACE, so it tumbles and falls about 11 m during the run.
# Real propellers lose their grip on the air in a fall that fast, which is piece 32's own job to test. This
# test is about the mixer signs and rate tracking, so it keeps the simple propeller.
patch("tests/test_control.cpp", [
 ("    QuadParams qp = QuadParams::from_cfg(cfg);\n",
  "    QuadParams qp = QuadParams::from_cfg(cfg);\n"
  "    qp.prop_area_m2 = 0;                           // simple propellers: this test tumbles and falls, see piece 32\n"),
], done_mark="simple propellers")

# The viewer starts its hover 3 m up, so it should ask for the throttle that holds a hover there.
patch("viewer/flight_viewer.cpp", [
 ("    const double START_HEIGHT = 3.0;\n",
  "    const double START_HEIGHT = 3.0;\n"
  "    fp.hover_throttle = hover_throttle(qp, START_HEIGHT);   // the air 3 m up is a touch thinner than at sea level\n"),
 ("fp.hover_throttle = hover_throttle(qp);", "fp.hover_throttle = hover_throttle(qp, START_HEIGHT);"),
], done_mark="hover_throttle(qp, START_HEIGHT)")
