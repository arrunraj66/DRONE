#!/usr/bin/env python3
# buildpage01.py: piece 60b, puts the BUILD tab into the VEHICLE page of flight_viewer.cpp. Run from ~/drone_cube/fc:  python3 tools/buildpage01.py
# All-or-nothing: every change is checked first (the old text must be found exactly once); nothing is written unless all of them can be made.
# A copy is kept as viewer/flight_viewer.cpp.bak_buildpage01. Safe to run twice. Needs pieces 51 and 60a first.
import os, shutil, sys
path = "viewer/flight_viewer.cpp"
if not os.path.exists(path):
    print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ?)");  sys.exit(1)
text = open(path).read()
ops = [
 ('#include "drone_pages.h"\n', '#include "drone_pages.h"\n#include "build_page.h"\n', 'build_page.h'),
 ('        gui::drones_reload(dui, knobs_file);\n    }\n',
  '        gui::drones_reload(dui, knobs_file);\n    }\n    gui::BuildUi bui;                               // the BUILD tab: parts from config/parts, a build, FLY THIS (piece 60b)\n'
  '    {   std::string cp = argc > 1 ? argv[1] : CFG_PATH;\n        const size_t sl = cp.find_last_of(\'/\');\n'
  '        gui::build_init(bui, sl == std::string::npos ? std::string() : cp.substr(0, sl + 1));\n    }\n', 'gui::build_init'),
 ('const char* const vtabs[4] = {"SELECT", "DESIGN", "LOOK", "NUMBERS"};', 'const char* const vtabs[5] = {"SELECT", "DESIGN", "BUILD", "LOOK", "NUMBERS"};', '"BUILD", "LOOK"'),
 ('if (live) gui::sub_tabs(vtabs, 4, sub_vehicle, DS.x);', 'if (live) gui::sub_tabs(vtabs, 5, sub_vehicle, DS.x);', 'sub_tabs(vtabs, 5'),
 ('                    if (sub_vehicle == 3) {                                  // tab NUMBERS AND WEATHER\n',
  '                    if (sub_vehicle == 4) {                                  // tab NUMBERS AND WEATHER\n', 'sub_vehicle == 4'),
 ('                    if (sub_vehicle == 2) {                                  // tab LOOK\n',
  '                    if (sub_vehicle == 2) {                                  // tab BUILD: pick parts, see the totals, fly the result\n'
  '                        VehicleKnobs fly_knobs;\n'
  '                        if (gui::build_panel(bui, knobs, &fly_knobs) && live) { knobs = fly_knobs;  apply_vehicle(nullptr, true);  restart(); }\n'
  '                    }\n'
  '                    if (sub_vehicle == 3) {                                  // tab LOOK\n', 'tab BUILD'),
]
new = text
for old, rep, marker in ops:
    if marker in new:
        print(f"'{marker}' already done");  continue
    if new.count(old) != 1:
        print(f"NOT changed. The text to replace was found {new.count(old)} times, need 1:\n   {old.strip()[:100]}");  sys.exit(1)
    new = new.replace(old, rep)
if new == text:
    print("nothing to do")
else:
    shutil.copy(path, path + ".bak_buildpage01")
    open(path, "w").write(new)
    print(f"{path} : patched")
print("buildpage01: done")
