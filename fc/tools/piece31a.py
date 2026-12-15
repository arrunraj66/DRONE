#!/usr/bin/env python3
# piece 31a: the ground. Four feet under the motor arms; a foot below ground is pushed up by a spring and
# damper and rubbed sideways by friction. Safe: changes nothing unless every old text is found exactly once.
import sys, shutil
def patch(path, edits, tag="bak_piece31a", done_mark=None):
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
 ("    double drag_rot      = 0;              // turning drag: N*m per (rad/s) of body turn rate (the air slows a spinning body)\n",
  "    double drag_rot      = 0;              // turning drag: N*m per (rad/s) of body turn rate (the air slows a spinning body)\n"
  "    // The ground (all default to 0 = no ground at all, so older files fall straight through):\n"
  "    double leg_drop_m    = 0;              // how far BELOW the middle the feet are, m. 0 = no feet, no ground\n"
  "    double ground_k      = 0;              // how hard the ground pushes back, N per metre a foot sinks in\n"
  "    double ground_c      = 0;              // how much the ground soaks up a landing, N per (m/s) of downward speed\n"
  "    double ground_mu     = 0;              // how much the feet grip, sideways force / downward force (rubber on grass is about 0.8)\n"),
], done_mark="leg_drop_m")

patch("sim/quadsim/quadsim.cpp", [
 ('    if (c.has("drag.rot_nms_per_rad")) p.drag_rot      = c.num("drag.rot_nms_per_rad");\n',
  '    if (c.has("drag.rot_nms_per_rad")) p.drag_rot      = c.num("drag.rot_nms_per_rad");\n'
  '    if (c.has("ground.leg_drop_m"))    p.leg_drop_m    = c.num("ground.leg_drop_m");       // optional lines: missing = no ground\n'
  '    if (c.has("ground.spring_n_per_m")) p.ground_k     = c.num("ground.spring_n_per_m");\n'
  '    if (c.has("ground.damp_n_per_ms")) p.ground_c      = c.num("ground.damp_n_per_ms");\n'
  '    if (c.has("ground.friction"))      p.ground_mu     = c.num("ground.friction");\n'
  '    if (p.leg_drop_m < 0 || p.ground_k < 0 || p.ground_c < 0 || p.ground_mu < 0) throw std::runtime_error("the ground.* numbers cannot be negative");\n'),
 ("    Vec3 a = rotate(s.q, force_body) * (1.0 / p.mass) + Vec3{0, 0, G};   // thrust + gravity (down = +z)\n",
  "    Vec3 force_world{0, 0, 0};\n"
  "    // The ground. Each foot sits under its motor arm, p.leg_drop_m below the middle. A foot that has gone\n"
  "    // below ground level is pushed back up by a spring (the deeper, the harder) and a damper (the faster it\n"
  "    // comes down, the harder), and is rubbed sideways by friction so the drone does not slide for ever.\n"
  "    if (p.leg_drop_m > 0 && p.ground_k > 0) {\n"
  "        const Vec3 v_body = rotate_inverse(s.q, s.vel);\n"
  "        for (int i = 0; i < 4; ++i) {\n"
  "            const Vec3 foot_body{p.x[i], p.y[i], p.leg_drop_m};       // from the middle to this foot, body axes (z down)\n"
  "            const Vec3 arm_world = rotate(s.q, foot_body);\n"
  "            const double depth = s.pos.z + arm_world.z;               // NED: z grows DOWNWARDS, so above 0 means under the ground\n"
  "            if (depth <= 0) continue;                                 // this foot is still in the air\n"
  "            const Vec3 v_foot = rotate(s.q, v_body + cross(s.omega, foot_body));   // how fast this foot moves, world axes\n"
  "            const double push = p.ground_k * depth + p.ground_c * std::max(0.0, v_foot.z);   // newtons, straight up\n"
  "            Vec3 f{0, 0, -push};                                      // up is -z in NED\n"
  "            const double side = std::sqrt(v_foot.x * v_foot.x + v_foot.y * v_foot.y);\n"
  "            if (side > 1e-9 && p.ground_mu > 0) {\n"
  "                const double grip = p.ground_mu * push * std::min(1.0, side / 0.05);   // eased in below 5 cm/s so a resting drone does not shiver\n"
  "                f.x = -grip * v_foot.x / side;  f.y = -grip * v_foot.y / side;\n"
  "            }\n"
  "            force_world = force_world + f;\n"
  "            torque = torque + cross(foot_body, rotate_inverse(s.q, f));   // the same force also twists the drone about its middle\n"
  "        }\n"
  "    }\n"
  "    Vec3 a = (rotate(s.q, force_body) + force_world) * (1.0 / p.mass) + Vec3{0, 0, G};   // thrust + ground + gravity (down = +z)\n"),
], done_mark="p.leg_drop_m > 0")

patch("libs/vehicle_check.h", [
 ('    if (c.has("drag.body_cda_m2") && c.num("drag.body_cda_m2") > 1.0) warn("drag.body_cda_m2 is " + fmt(c.num("drag.body_cda_m2")) + " m^2: that is a very big drone (a small quad is about 0.01 to 0.1)");\n',
  '    if (c.has("drag.body_cda_m2") && c.num("drag.body_cda_m2") > 1.0) warn("drag.body_cda_m2 is " + fmt(c.num("drag.body_cda_m2")) + " m^2: that is a very big drone (a small quad is about 0.01 to 0.1)");\n'
  '\n'
  '    // ---- the ground and the feet (optional lines) ----\n'
  '    for (const char* k : {"ground.leg_drop_m", "ground.spring_n_per_m", "ground.damp_n_per_ms", "ground.friction"})\n'
  '        if (c.has(k) && c.num(k) < 0) err(std::string(k) + " is negative: the ground pushes up and the feet grip, neither can be below zero");\n'
  '    if (c.has("ground.leg_drop_m") && c.num("ground.leg_drop_m") > 1.0) warn("ground.leg_drop_m is " + fmt(c.num("ground.leg_drop_m")) + " m: that is a very tall undercarriage (0.05 to 0.3 is usual)");\n'
  '    if (c.has("ground.friction") && c.num("ground.friction") > 2.0) warn("ground.friction is " + fmt(c.num("ground.friction")) + ": feet do not usually grip harder than about 1");\n'),
], done_mark="ground.leg_drop_m")

patch("config/vehicle.cfg", [
 ("drag.rot_nms_per_rad     = 0           # turning drag: N*m per rad/s of turn rate (small: about 0.001 to 0.01)\n",
  "drag.rot_nms_per_rad     = 0           # turning drag: N*m per rad/s of turn rate (small: about 0.001 to 0.01)\n"
  "\n"
  "# Piece 31: the ground. All optional. With no spring the drone falls straight through, as before.\n"
  "# The feet sit under the motor arms, this far below the middle. The spring and damper are the ground AND the\n"
  "# flex of the legs together; a stiffer spring squashes less but needs smaller simulator steps.\n"
  "ground.leg_drop_m        = 0.12        # feet this far below the middle of the drone, m (X500 about 0.12)\n"
  "ground.spring_n_per_m    = 2000        # how hard the ground pushes back, N per metre a foot sinks in\n"
  "ground.damp_n_per_ms     = 40          # how much a landing is soaked up, N per m/s of downward speed\n"
  "ground.friction          = 0.8         # how much the feet grip sideways (rubber on grass about 0.8)\n"),
], done_mark="ground.leg_drop_m")

patch("CMakeLists.txt", [
 ("quad_test(test_drag quadsim)", "quad_test(test_drag quadsim)\nquad_test(test_ground quadsim)"),
], done_mark="test_ground")

# The six tests that fly in free space start at height 0, which with feet means "buried in the ground".
# They say so now, instead of silently sitting on it.
OFF = "                              // this test flies in free space: no feet, no ground (piece 31)\n"
for f, line in [("tests/test_quadsim_openloop.cpp", "    QuadParams p = QuadParams::from_cfg(cfg);\n"),
                ("tests/test_drag.cpp",             "    QuadParams base = QuadParams::from_cfg(cfg);\n"),
                ("tests/test_frame.cpp",            "        QuadParams p = QuadParams::from_cfg(c);\n"),
                ("tests/test_sensors.cpp",          "    QuadParams qp = QuadParams::from_cfg(cfg);\n"),
                ("tests/test_control.cpp",          "    QuadParams qp = QuadParams::from_cfg(cfg);\n"),
                ("tests/test_flight_attitude.cpp",  "    QuadParams qp = QuadParams::from_cfg(cfg);\n")]:
    name = line.strip().split()[1]
    pad = line[:len(line) - len(line.lstrip())]
    patch(f, [(line, line + pad + name + ".leg_drop_m = 0;" + OFF)], done_mark="no feet, no ground")
