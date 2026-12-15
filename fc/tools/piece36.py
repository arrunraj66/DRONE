#!/usr/bin/env python3
# piece 36: the last two bits of physics.
#   GROUND EFFECT   close to the ground the downwash cannot get away, so the same motors lift more.
#   ROTOR GYROSCOPE a spinning propeller is a gyroscope and resists being tilted.
# Both are optional lines in vehicle.cfg. Safe: changes nothing unless every old text is found exactly once.
import sys, shutil
def patch(path, edits, tag="bak_piece36", done_mark=None):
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

patch("sim/quadsim/quadsim.h", [
 ("    double prop_area_m2  = 0;              // the circle one propeller sweeps, m^2 (pi x radius^2)\n",
  "    double prop_area_m2  = 0;              // the circle one propeller sweeps, m^2 (pi x radius^2)\n"
  "    double prop_inertia  = 0;              // how hard ONE spinning propeller is to tilt, kg m^2. 0 = no gyroscope\n"
  "    bool   ground_effect = false;          // near the ground the downwash cannot escape and the drone lifts more\n"),
], done_mark="prop_inertia")

patch("sim/quadsim/quadsim.cpp", [
 ('        p.prop_area_m2 = 3.14159265358979 * (d / 2) * (d / 2);\n    }\n',
  '        p.prop_area_m2 = 3.14159265358979 * (d / 2) * (d / 2);\n    }\n'
  '    if (c.has("prop.inertia_kgm2")) {\n'
  '        p.prop_inertia = c.num("prop.inertia_kgm2");\n'
  '        if (p.prop_inertia < 0) throw std::runtime_error("prop.inertia_kgm2 cannot be negative");\n'
  '    }\n'
  '    if (c.has("ground.effect")) p.ground_effect = c.num("ground.effect") != 0;\n'),
 ("            T = (rho / RHO0) * T - 0.5 * rho * p.prop_area_m2 * v_in * v_in;\n"
  "            if (T < 0) T = 0;                                   // a propeller cannot pull the drone down\n",
  "            T = (rho / RHO0) * T - 0.5 * rho * p.prop_area_m2 * v_in * v_in;\n"
  "            if (T < 0) T = 0;                                   // a propeller cannot pull the drone down\n"
  "            T *= ground_gain;                                   // and more of it close to the ground (see below)\n"),
 ("    const bool disc = p.prop_area_m2 > 0;\n",
  "    const bool disc = p.prop_area_m2 > 0;\n"
  "    // Ground effect. A hovering propeller pushes a column of air downwards. Close to the ground that air\n"
  "    // cannot get out of the way, it piles up underneath, and the same motors lift more. The usual formula\n"
  "    // (Cheeseman and Bennett) is   thrust near the ground / thrust high up = 1 / (1 - (R / 4z)^2)\n"
  "    // with R the propeller's radius and z its height. At one radius up that is +7%; at two radii, +2%;\n"
  "    // by three it has all but gone. Very close to the ground the formula runs away, so it is capped.\n"
  "    double ground_gain = 1;\n"
  "    if (disc && p.ground_effect) {\n"
  "        const double radius = std::sqrt(p.prop_area_m2 / 3.14159265358979);\n"
  "        const double z = std::max(0.15 * radius, -s.pos.z);      // height of the propellers above the ground\n"
  "        const double k = radius / (4 * z);\n"
  "        ground_gain = std::min(1.4, 1.0 / std::max(0.05, 1.0 - k * k));\n"
  "    }\n"),
 ("    Vec3 r = torque - cross(s.omega, Iw) - s.omega * p.drag_rot;      // the last part: the air slows a turning body\n",
  "    // The propellers are gyroscopes. Each one stores angular momentum along the body's z axis; tilt the\n"
  "    // drone and that momentum pushes back SIDEWAYS, at right angles to both. Twist = -(body rate) x (stored\n"
  "    // momentum). On a quad the two clockwise and two anticlockwise propellers cancel while all four spin at\n"
  "    // the same rate, so it shows up only while yawing or snapping about, which is exactly when it matters.\n"
  "    Vec3 gyro{0, 0, 0};\n"
  "    if (p.prop_inertia > 0) {\n"
  "        double hz = 0;\n"
  "        for (int i = 0; i < 4; ++i) hz += p.spin[i] * s.motor_w[i];\n"
  "        hz *= p.prop_inertia;\n"
  "        gyro = {-s.omega.y * hz, s.omega.x * hz, 0};\n"
  "    }\n"
  "    Vec3 r = torque + gyro - cross(s.omega, Iw) - s.omega * p.drag_rot;   // the last part: the air slows a turning body\n"),
], done_mark="ground_gain")

patch("libs/vehicle_check.h", [
 ('        if (rmax > 0 && d > 0 && d / 2 > rmax * 1.2) warn("the propellers (" + fmt(d) + " m across) would hit each other on arms of " + fmt(rmax) + " m");\n    }\n',
  '        if (rmax > 0 && d > 0 && d / 2 > rmax * 1.2) warn("the propellers (" + fmt(d) + " m across) would hit each other on arms of " + fmt(rmax) + " m");\n    }\n'
  '    if (c.has("prop.inertia_kgm2")) {\n'
  '        const double j = c.num("prop.inertia_kgm2");\n'
  '        if (j < 0) err("prop.inertia_kgm2 is negative");\n'
  '        else if (j > 0.01) warn("prop.inertia_kgm2 is " + fmt(j) + ": a 10 inch propeller is nearer 0.0001 kg m^2");\n'
  '    }\n'),
], done_mark="prop.inertia_kgm2")

patch("config/vehicle.cfg", [
 ("prop.diameter_m          = 0.254       # how wide one propeller is, metres (10 inch = 0.254, 7 inch = 0.178)\n",
  "prop.diameter_m          = 0.254       # how wide one propeller is, metres (10 inch = 0.254, 7 inch = 0.178)\n"
  "# Piece 36: a spinning propeller is a gyroscope and fights being tilted. Treat the blade as a thin rod:\n"
  "# inertia = propeller mass x diameter^2 / 12, plus a little for the motor bell. A 15 g 10 inch pair is\n"
  "# about 0.0001 kg m^2. 0 = no gyroscope. On a quad it cancels out at a steady hover and only shows in\n"
  "# quick yaws and flips, which is exactly where it matters.\n"
  "prop.inertia_kgm2        = 0.0001      # how hard ONE spinning propeller is to tilt\n"
  "# Piece 36: ground effect. Within about two propeller radii of the ground the downwash piles up underneath\n"
  "# and the drone lifts more for the same throttle. It changes what a hover throttle MEANS near the ground,\n"
  "# so it is off until you ask for it. 1 = on.\n"
  "ground.effect            = 0           # 1 = the drone floats on its own downwash near the ground\n"),
], done_mark="prop.inertia_kgm2")

patch("CMakeLists.txt", [
 ("quad_test(test_flight_fit quadsim)", "quad_test(test_flight_fit quadsim)\nquad_test(test_near_ground quadsim)"),
], done_mark="test_near_ground")
