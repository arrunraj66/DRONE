#!/usr/bin/env python3
# piece29c.py: adds the VEHICLE tab to the viewer menu (arm, weight, fan rpm, thrust, three drag numbers).
# Run it from ~/drone_cube/fc :   python3 tools/piece29c.py        (checks first; changes nothing if any old text is not found exactly once)
import os, shutil, sys

FV = "viewer/flight_viewer.cpp"
MN = "viewer/menu.h"
EDITS = [
 (FV, '#include <cmath>\n#include <cstdio>\n#include <memory>\n',
      '#include <cmath>\n#include <cstdio>\n#include <cstring>\n#include <memory>\n#include <stdexcept>\n'),
 (FV, '#include "menu.h"\n',
      '#include "menu.h"\n#include "vehicle_knobs.h"\n'),
 (FV, '    double prop_clock = glfwGetTime();\n',
      '''    double prop_clock = glfwGetTime();

    // The vehicle (menu tab VEHICLE): arm length, weight, fan speed, thrust and drag. Each change rebuilds the simulator numbers,
    // the flight side's hover throttle and mixer, redraws the drone at the new size, and restarts the run. Nothing is written to your files
    // (Enter prints the lines; for arm and weight use frame_calc --apply, it works out the inertia too).
    const QuadParams qp_file = qp;
    const VehicleKnobs knobs_file = knobs_from(qp_file, cfg);
    VehicleKnobs knobs = knobs_file, knobs_prev = knobs_file;
    menu.add("VEHICLE", "ARM",         "",                     "M",    &knobs.arm_m,         true, 0.01,  0, 1.0);
    menu.add("VEHICLE", "WEIGHT",      "body.mass_kg",         "KG",   &knobs.mass_kg,       true, 0.1,   0, 20);
    menu.add("VEHICLE", "MAX RPM",     "motor.max_rpm",        "RPM",  &knobs.max_rpm,       true, 500,   0, 60000);
    menu.add("VEHICLE", "MAX THRUST",  "motor.max_thrust_n",   "N",    &knobs.max_thrust_n,  true, 1.0,   0, 200);
    menu.add("VEHICLE", "BODY DRAG",   "drag.body_cda_m2",     "M2",   &knobs.drag_body_cda, true, 0.01,  0, 1.0);
    menu.add("VEHICLE", "ROTOR DRAG",  "drag.rotor_n_per_ms",  "N/M/S", &knobs.drag_rotor,   true, 0.05,  0, 3.0);
    menu.add("VEHICLE", "TURN DRAG",   "drag.rot_nms_per_rad", "NMS/RAD", &knobs.drag_rot,   true, 0.002, 0, 0.1);
    auto apply_vehicle = [&]() {
        knobs.sanitize();
        if (menu.selected().value == &knobs.max_rpm && knobs_prev.max_rpm > 0)                 // a faster fan on the same propeller pushes with rpm squared
            knobs.max_thrust_n *= (knobs.max_rpm / knobs_prev.max_rpm) * (knobs.max_rpm / knobs_prev.max_rpm);
        try { qp = params_from(knobs, qp_file, knobs_file); }
        catch (const std::exception& e) { std::fprintf(stderr, "vehicle change refused: %s\\n", e.what());  knobs = knobs_prev;  return; }
        knobs_prev = knobs;
        fp.hover_throttle = hover_throttle(qp);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
        for (int i = 0; i < 4; ++i) { rig.mx[i] = qp.x[i];  rig.my[i] = qp.y[i];  rig.spin[i] = qp.spin[i]; }
        const double tw = 4 * knobs.max_thrust_n / (knobs.mass_kg * 9.80665);
        std::printf("vehicle: arm %.3f m, weight %.3f kg, %.0f rpm, %.2f N per motor  ->  thrust/weight %.2f, hover throttle %.3f%s\\n",
                    knobs.arm_m, knobs.mass_kg, knobs.max_rpm, knobs.max_thrust_n, tw, fp.hover_throttle, tw < 1 ? "   CANNOT LIFT OFF" : "");
    };
'''),
 (FV, '            if (pressed_once(GLFW_KEY_ENTER)) menu.print_all();\n',
      '''            if (pressed_once(GLFW_KEY_ENTER)) {
                menu.print_all();
                std::printf("# arm and weight (with the inertia that goes with them) go into vehicle.cfg with:  ./build/frame_calc --arm %.4g --mass %.4g --apply\\n", knobs.arm_m, knobs.mass_kg);
            }
'''),
 (FV, '            if (menu_changed && menu.selected_restarts()) restart();\n',
      '''            if (menu_changed && std::strcmp(menu.selected().group, "VEHICLE") == 0) apply_vehicle();      // new vehicle numbers first, then the restart below uses them
            if (menu_changed && menu.selected_restarts()) restart();
'''),
 (MN, '            else std::printf("%s = %.6g\\n", it.cfg_key, *it.value);\n',
      '            else if (it.cfg_key[0] == 0) std::printf("# %s %s = %.6g %s\\n", it.group, it.label, *it.value, it.unit);       // a line with no file name of its own\n'
      '            else std::printf("%s = %.6g\\n", it.cfg_key, *it.value);\n'),
 (MN, 'paste the lines you like into config/sim_sensors.cfg)', 'sensor lines go into config/sim_sensors.cfg, vehicle lines into config/vehicle.cfg)'),
 (MN, 'WIDTH = 440;', 'WIDTH = 480;'),
 (MN, '"%.4g", *it.value);', '"%.5g", *it.value);'),     # 10893 must not show as 1.089E+04
 (MN, '"SENSOR MENU    F1 HIDE"', '"MENU    F1 HIDE"'),
 (MN, '"TAB SENSOR   [ ] LINE   - = CHANGE"', '"TAB GROUP   [ ] LINE   - = CHANGE"'),
]
texts = {}
for path, old, new in EDITS:
    if path not in texts:
        if not os.path.exists(path): sys.exit("file not found: " + path + "  (run this from ~/drone_cube/fc)")
        texts[path] = open(path).read()
if all(new in texts[path] for path, old, new in EDITS):
    print("already applied: nothing to do"); sys.exit(0)
if not os.path.exists("libs/vehicle_knobs.h"): sys.exit("libs/vehicle_knobs.h is missing: create it first (step 3a)")
for path, old, new in EDITS:
    n = texts[path].count(old)
    if n != 1: sys.exit(f"STOP: in {path} this text appears {n} times (need exactly 1). Nothing was changed.\n--- looked for:\n{old}")
for path in texts: shutil.copy(path, path + ".bak_piece29c")
for path, old, new in EDITS: texts[path] = texts[path].replace(old, new, 1)
for path, t in texts.items(): open(path, "w").write(t)
print("edited:", ", ".join(sorted(texts)))
