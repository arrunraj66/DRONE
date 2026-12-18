#!/usr/bin/env python3
# drones01.py: piece 51, the SELECT and DESIGN tabs of the VEHICLE page. Run from ~/drone_cube/fc after shell02.py:  python3 tools/drones01.py
# Changes viewer/flight_viewer.cpp and CMakeLists.txt. Every edit is checked first, a file is changed all or nothing, a copy is kept as <file>.bak_drones01.
import os, re, shutil, sys

def edit(path, ops):
    if not os.path.exists(path):
        print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ?)");  return False
    text = open(path).read();  notes = [];  n = 0
    for op in ops:
        kind = op[0]
        if kind == "sub":                                   # exact piece of text -> new text
            _, old, new = op
            if new in text: continue
            if text.count(old) != 1: notes.append(f"found {text.count(old)} times (need 1): {old.strip()}");  continue
            text = text.replace(old, new);  n += 1
        elif kind == "after":                               # new lines after the line that contains the anchor
            _, anchor, new = op
            if new.strip().split("\n")[0].strip() in text: continue
            lines = text.split("\n");  hits = [i for i, l in enumerate(lines) if anchor in l]
            if len(hits) != 1: notes.append(f"line with '{anchor}' found {len(hits)} times (need 1)");  continue
            lines.insert(hits[0] + 1, new);  text = "\n".join(lines);  n += 1
    if notes:
        print(f"{path} : NOT changed");  [print("    " + x) for x in notes];  return False
    if n:
        shutil.copy(path, path + ".bak_drones01");  open(path, "w").write(text)
    print(f"{path} : {'patched (%d changes)' % n if n else 'already done'}");  return True

ok = all(os.path.exists(f) for f in ("viewer/drone_pages.h", "libs/drones.h", "tests/test_drones.cpp"))
if not ok: print("a new file is missing (viewer/drone_pages.h, libs/drones.h or tests/test_drones.cpp): create it first")
I = " " * 20
ok &= edit("viewer/flight_viewer.cpp", [
    ("after", '#include "subtabs.h"', '#include "drone_pages.h"'),
    ("after", "VehicleKnobs knobs = knobs_file, knobs_prev = knobs_file;",
     "    gui::DroneUi dui;                               // the SELECT and DESIGN tabs: named drones, built in and from config/drones/*.drone (piece 51)\n"
     "    {   std::string cp = argc > 1 ? argv[1] : CFG_PATH;\n"
     "        const size_t sl = cp.find_last_of('/');\n"
     "        dui.folder = (sl == std::string::npos ? std::string() : cp.substr(0, sl + 1)) + \"drones\";\n"
     "        gui::drones_reload(dui, knobs_file);\n"
     "    }"),
    # the old tabs move to places 2 and 3 (the order of these two matters: first rename the old numbers, then add the new tabs)
    ("sub", 'const char* const vtabs[2] = {"LOOK", "NUMBERS AND WEATHER"};', 'const char* const vtabs[4] = {"SELECT", "DESIGN", "LOOK", "NUMBERS"};'),
    ("sub", "gui::sub_tabs(vtabs, 2, sub_vehicle, DS.x)", "gui::sub_tabs(vtabs, 4, sub_vehicle, DS.x)"),
    ("sub", "if (sub_vehicle == 0) {", "if (sub_vehicle == 2) {"),
    ("sub", "if (sub_vehicle == 1) {", "if (sub_vehicle == 3) {"),
    ("after", "gui::sub_tabs(vtabs",
     I + "if (sub_vehicle == 0) {                                  // tab SELECT: pick a drone\n"
     + I + "    const int pick = gui::drone_select_panel(dui, knobs);\n"
     + I + "    if (pick >= 0 && live) { knobs = dui.list[pick].k;  apply_vehicle(nullptr, true);  restart(); }\n"
     + I + "}\n"
     + I + "if (sub_vehicle == 1) {                                  // tab DESIGN: change the drone, see it, save it\n"
     + I + "    const gui::Event dev = gui::drone_design_panel(dui, knobs, knobs_file);\n"
     + I + "    if (live) {\n"
     + I + "        if (dev.reset) { knobs = knobs_file;  apply_vehicle(nullptr, true);  restart(); }\n"
     + I + "        else if (dev.changed) { apply_vehicle(dev.changed, dev.released);  if (dev.released) restart(); }\n"
     + I + "    }\n"
     + I + "}"),
])
ok &= edit("CMakeLists.txt", [
    ("after", "quad_test(test_vehicle_knobs hal_sim flight)", "quad_test(test_drones hal_sim flight)"),
])
print("drones01: done" if ok else "drones01: some edits could not be placed (each file is all or nothing; fix the line it names, then run it again)")
sys.exit(0 if ok else 1)
