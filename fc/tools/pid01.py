#!/usr/bin/env python3
# pid01.py: piece 56, the PID page (step test, gain sliders, live graphs, the loop picture).
# Run from ~/drone_cube/fc after worldpage02.py:  python3 tools/pid01.py
# Changes viewer/rail.h and viewer/flight_viewer.cpp. Every edit is checked first, the file is changed all or nothing, a copy is kept as <file>.bak_pid01.
import os, shutil, sys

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
        shutil.copy(path, path + ".bak_pid01");  open(path, "w").write(text)
    print(f"{path} : {'patched (%d changes)' % n if n else 'already done'}");  return True

ok = edit("viewer/rail.h", [        # PID is a real page now (only KALMAN and HITL are still "coming soon")
    ("sub", "soon = p >= 5;", "soon = p >= 6;"),
    ("sub", "The pages that do are FLIGHT, VEHICLE, WORLD, SENSORS and HELP.", "The pages that do are FLIGHT, VEHICLE, WORLD, SENSORS, PID and HELP."),
])
ok &= edit("viewer/flight_viewer.cpp", [
    ("after", '#include "world_page.h"', '#include "pid_page.h"'),
    ("after", "int sub_world = 0;", "    gui::PidUi pid;                                         // the PID page: step test, graphs, tab"),
    ("after", "double yaw_rate = ((held(GLFW_KEY_O)",
     "        gui::pid_step_command(pid, sim_time, roll_t, pitch_t);      // a PID step test takes over roll or pitch while it runs"),
    ("after", "flight->step(*hal);",
     "            gui::pid_record(pid, sim_time + LOOP, roll_t, pitch_t, yaw_target, flight->estimator().attitude(), hal->sim().s.q, hal->sim().s.omega, flight->params().att);"),
    ("sub", "} else if (page >= 5) {",
     "} else if (page == 5) {                          // ---- PID: the two loops, their gains, a step test\n"
     "                    const char* const ptabs[2] = {\"TUNE\", \"HOW IT WORKS\"};\n"
     "                    if (live) gui::sub_tabs(ptabs, 2, pid.tab, DS.x);\n"
     "                    if (pid.tab == 0) {\n"
     "                        Params live_p = flight->params();\n"
     "                        if (gui::pid_tune_panel(pid, live_p)) { flight->set_params(live_p);  fp.rate = live_p.rate;  fp.att = live_p.att; }\n"
     "                    } else {\n"
     "                        gui::pid_how_panel(pid, flight->params());\n"
     "                    }\n"
     "                    gui::pid_response_panel(pid, sim_time, ImGui::GetIO().DisplaySize.x);\n"
     "                } else if (page >= 6) {"),
])
print("pid01: done" if ok else "pid01: some edits could not be placed (the file is untouched; fix the line it names, then run it again)")
sys.exit(0 if ok else 1)
