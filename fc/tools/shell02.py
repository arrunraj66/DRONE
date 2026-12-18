#!/usr/bin/env python3
# shell02.py: batch A, part 2: tabs inside the SENSORS and VEHICLE pages, and a HUD selector instead of the HUD tick box.
# Run from ~/drone_cube/fc after shell01.py:  python3 tools/shell02.py   (same rules: checked first, all or nothing per file, backup .bak_shell02)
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
        elif kind == "after":                               # a new line after the line that contains the anchor
            _, anchor, new = op
            if new.strip().split("\n")[0].strip() in text: continue
            lines = text.split("\n");  hits = [i for i, l in enumerate(lines) if anchor in l]
            if len(hits) != 1: notes.append(f"line with '{anchor}' found {len(hits)} times (need 1)");  continue
            lines.insert(hits[0] + 1, new);  text = "\n".join(lines);  n += 1
        elif kind == "regex":                               # a pattern (must match once) -> new text; \1 is the first group
            _, pat, new, marker = op
            if marker in text: continue
            m = list(re.finditer(pat, text, re.M))
            if len(m) != 1: notes.append(f"pattern {pat} found {len(m)} times (need 1)");  continue
            text = text[:m[0].start()] + m[0].expand(new) + text[m[0].end():];  n += 1
    if notes:
        print(f"{path} : NOT changed");  [print("    " + x) for x in notes];  return False
    if n:
        shutil.copy(path, path + ".bak_shell02");  open(path, "w").write(text)
    print(f"{path} : {'patched (%d changes)' % n if n else 'already done'}");  return True

ok = os.path.exists("viewer/subtabs.h")
if not ok: print("viewer/subtabs.h is missing: create it first (the cat command of this piece)")
I = "                    "      # the indent of the page code
ok &= edit("viewer/flight_viewer.cpp", [
    ("after", '#include "rail.h"', '#include "subtabs.h"'),
    ("after", "bool hud_woken = false;", "    int sub_vehicle = 0, sub_sensors = 0;                   // the tab that is open inside the VEHICLE and the SENSORS page"),
    # ---- VEHICLE: tab 0 = look, tab 1 = numbers and weather
    ("regex", r"^([ \t]*)\} else if \(page == 1\) \{[^\n]*\n",
     "\\g<0>\\1    const char* const vtabs[2] = {\"LOOK\", \"NUMBERS AND WEATHER\"};\n\\1    if (live) gui::sub_tabs(vtabs, 2, sub_vehicle, DS.x);\n", "vtabs[2]"),
    ("regex", r"^([ \t]*)if \(gui::panel_begin\(\"APPEARANCE\"",
     "\\1if (sub_vehicle == 0) {                                  // tab LOOK\n\\1if (gui::panel_begin(\"APPEARANCE\"", "tab LOOK"),
    ("regex", r"^([ \t]*)gui::Live liv;",
     "\\1}\n\\1if (sub_vehicle == 1) {                                  // tab NUMBERS AND WEATHER\n\\1gui::Live liv;", "tab NUMBERS AND WEATHER"),
    ("regex", r"(else if \(ev\.changed\)[^\n]*\n[ \t]*\}[ \t]*\n)",
     "\\1                    }                                           // end of the tab NUMBERS AND WEATHER\n", "end of the tab NUMBERS"),
    ("sub", 'ImGui::Checkbox("Head-up display", &show_hud);',
     'ImGui::SetNextItemWidth(150 * gui::fonts().scale);\n                        ImGui::Combo("Head-up display", &hud_mode, "auto\\0always on\\0off\\0");'),
    # ---- SENSORS: OVERVIEW (as before), BAROMETER, COMPASS, IMU
    ("regex", r"^([ \t]*)\} else if \(page == 2\) \{[^\n]*\n",
     "\\g<0>\\1    const char* const stabs[4] = {\"OVERVIEW\", \"BAROMETER\", \"COMPASS\", \"IMU\"};\n\\1    if (live) gui::sub_tabs(stabs, 4, sub_sensors, DS.x);\n", "stabs[4]"),
    ("sub", 'ImGui::Checkbox("Barometer", &show_baro);  ImGui::SameLine();  ImGui::Checkbox("Compass", &show_mag);',
     'if (sub_sensors == 0) { ImGui::Checkbox("Barometer", &show_baro);  ImGui::SameLine();  ImGui::Checkbox("Compass", &show_mag); }'),
    ("sub", "if (show_baro && !baro_pts.empty())", "if ((sub_sensors == 0 ? show_baro : sub_sensors == 1) && !baro_pts.empty())"),
    ("sub", "if (show_mag && !mag_pts.empty())", "if ((sub_sensors == 0 ? show_mag : sub_sensors == 2) && !mag_pts.empty())"),
    ("after", "ImVec4(1.00f, 0.25f, 0.30f, 1), ImVec4(0.30f, 1.00f, 0.65f, 1), 170 * gui::fonts().scale);",
     "                        if (sub_sensors == 3) ImGui::TextWrapped(\"The inertial sensor has no graph yet. Its gyro and accelerometer traces come with the PID page. Its noise and bias numbers are on the right.\");"),
    ("sub", "gui::heading(titles[g]);", "if (sub_sensors > 0 && g != sub_sensors - 1) continue;            // a tab shows one sensor\n                            gui::heading(titles[g]);"),
])
print("shell02: done" if ok else "shell02: some edits could not be placed (each file is all or nothing; fix the line it names, then run it again, finished edits are skipped)")
sys.exit(0 if ok else 1)
