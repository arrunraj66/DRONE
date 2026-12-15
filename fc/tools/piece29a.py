#!/usr/bin/env python3
# piece29a.py: adds AIR DRAG to the simulator. Run it from ~/drone_cube/fc :   python3 tools/piece29a.py
# It first checks that every old text occurs exactly ONCE; if not, it changes nothing and says which one did not match.
import os, shutil, sys

EDITS = [
 ("sim/quadsim/quadsim.h",
  "    std::array<double, 4> x, y, spin;      // motor position (m, FRD) and spin sign (+1 = CCW)\n",
  "    std::array<double, 4> x, y, spin;      // motor position (m, FRD) and spin sign (+1 = CCW)\n"
  "    // Air drag (all three default to 0 = no drag, so older files behave as before):\n"
  "    double drag_body_cda = 0;              // body drag: Cd * frontal area, m^2.   Force = 1/2 * air density * CdA * speed^2, against the motion\n"
  "    double drag_rotor    = 0;              // propeller drag: N per (m/s) of sideways speed when the motors run at full speed (less at lower speed)\n"
  "    double drag_rot      = 0;              // turning drag: N*m per (rad/s) of body turn rate (the air slows a spinning body)\n"),
 ("sim/quadsim/quadsim.cpp",
  "    if (!(p.mass > 0))                                   throw std::runtime_error(\"body.mass_kg must be above 0\");\n",
  "    if (c.has(\"drag.body_cda_m2\"))      p.drag_body_cda = c.num(\"drag.body_cda_m2\");          // optional lines: missing = no drag\n"
  "    if (c.has(\"drag.rotor_n_per_ms\"))  p.drag_rotor    = c.num(\"drag.rotor_n_per_ms\");\n"
  "    if (c.has(\"drag.rot_nms_per_rad\")) p.drag_rot      = c.num(\"drag.rot_nms_per_rad\");\n"
  "    if (p.drag_body_cda < 0 || p.drag_rotor < 0 || p.drag_rot < 0) throw std::runtime_error(\"the drag.* numbers cannot be negative\");\n"
  "    if (!(p.mass > 0))                                   throw std::runtime_error(\"body.mass_kg must be above 0\");\n"),
 ("sim/quadsim/quadsim.cpp",
  "constexpr double G = 9.80665;\n",
  "constexpr double G = 9.80665;\nconstexpr double AIR_DENSITY = 1.225;        // kg/m^3 at sea level, 15 C\n"),
 ("sim/quadsim/quadsim.cpp",
  "    Vec3 a = rotate(s.q, force_body) * (1.0 / p.mass) + Vec3{0, 0, G};   // thrust + gravity (down = +z)\n",
  "    // Propeller drag: sideways wind through the spinning propellers pushes back, more when they spin faster. Works in body axes (x, y only).\n"
  "    if (p.drag_rotor > 0) {\n"
  "        const Vec3 vb = rotate_inverse(s.q, s.vel);\n"
  "        const double spin_share = (s.motor_w[0] + s.motor_w[1] + s.motor_w[2] + s.motor_w[3]) / (4.0 * p.w_max);   // 0 = stopped, 1 = full speed\n"
  "        force_body.x -= p.drag_rotor * spin_share * vb.x;\n"
  "        force_body.y -= p.drag_rotor * spin_share * vb.y;\n"
  "    }\n"
  "    Vec3 a = rotate(s.q, force_body) * (1.0 / p.mass) + Vec3{0, 0, G};   // thrust + gravity (down = +z)\n"
  "    // Body drag: the air pushes against the motion, with a force that grows with the SQUARE of the speed (in world axes).\n"
  "    if (p.drag_body_cda > 0) {\n"
  "        const double speed = std::sqrt(s.vel.x * s.vel.x + s.vel.y * s.vel.y + s.vel.z * s.vel.z);\n"
  "        a = a - s.vel * (0.5 * AIR_DENSITY * p.drag_body_cda * speed / p.mass);\n"
  "    }\n"),
 ("sim/quadsim/quadsim.cpp",
  "    Vec3 r = torque - cross(s.omega, Iw);\n",
  "    Vec3 r = torque - cross(s.omega, Iw) - s.omega * p.drag_rot;      // the last part: the air slows a turning body\n"),
 ("libs/vehicle_check.h",
  "    // ---- chip mounts:",
  "    // ---- air drag (optional lines) ----\n"
  "    for (const char* k : {\"drag.body_cda_m2\", \"drag.rotor_n_per_ms\", \"drag.rot_nms_per_rad\"})\n"
  "        if (c.has(k) && c.num(k) < 0) err(std::string(k) + \" is negative: drag always works against the motion\");\n"
  "    if (c.has(\"drag.body_cda_m2\") && c.num(\"drag.body_cda_m2\") > 1.0) warn(\"drag.body_cda_m2 is \" + fmt(c.num(\"drag.body_cda_m2\")) + \" m^2: that is a very big drone (a small quad is about 0.01 to 0.1)\");\n"
  "\n    // ---- chip mounts:"),
 ("CMakeLists.txt",
  "quad_test(test_quadsim_openloop quadsim)\n",
  "quad_test(test_quadsim_openloop quadsim)\nquad_test(test_drag quadsim)\n"),
]
CFG_LINES = '''
# Piece 29: air drag. All optional, 0 = no drag. Drag is a property of the real drone (the flight code does not use it).
drag.body_cda_m2         = 0           # body drag: Cd x frontal area in m^2 (X500 about 0.04). Force = 1/2 x 1.225 x CdA x speed^2
drag.rotor_n_per_ms      = 0           # propeller drag: newtons per m/s of sideways speed at full motor speed (about 0.3 for a 1 kg drone)
drag.rot_nms_per_rad     = 0           # turning drag: N*m per rad/s of turn rate (small: about 0.001 to 0.01)
'''

texts = {}
for path, old, new in EDITS:
    if path not in texts:
        if not os.path.exists(path): sys.exit("file not found: " + path + "  (run this from ~/drone_cube/fc)")
        texts[path] = open(path).read()
done = [new in texts[path] for path, old, new in EDITS]
if all(done):
    print("already applied: nothing to do")
else:
    for path, old, new in EDITS:
        if texts[path].count(old) != 1:
            sys.exit(f"STOP: in {path} the expected old text appears {texts[path].count(old)} times (need exactly 1). Nothing was changed.\n--- looked for:\n{old}")
    for path in texts:
        shutil.copy(path, path + ".bak_piece29")
    for path, old, new in EDITS:
        texts[path] = texts[path].replace(old, new, 1)
    for path, t in texts.items():
        open(path, "w").write(t)
    print("edited:", ", ".join(sorted(texts)))
cfg = open("config/vehicle.cfg").read()
if "drag.body_cda_m2" not in cfg:
    shutil.copy("config/vehicle.cfg", "config/vehicle.cfg.bak_piece29")
    open("config/vehicle.cfg", "a").write(CFG_LINES)
    print("added the three drag lines to config/vehicle.cfg")
