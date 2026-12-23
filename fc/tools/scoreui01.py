#!/usr/bin/env python3
# scoreui01.py: piece 64e2, puts the SCORE tab on the PID page. Run from ~/drone_cube/fc:  python3 tools/scoreui01.py
# Needs viewer/score_page.h in place first, and pieces 64d2 and 64e1. Check-first, all-or-nothing, copy kept as
# viewer/flight_viewer.cpp.bak_scoreui01. Safe to run twice.
import os, shutil, sys

f = "viewer/flight_viewer.cpp"
if not os.path.exists("viewer/score_page.h"):
    print("viewer/score_page.h : NOT FOUND (write it first, then run this)");  sys.exit(1)
try:
    t = open(f).read()
except OSError:
    print(f"{f} : NOT FOUND (are you in ~/drone_cube/fc ?)");  sys.exit(1)
if "score_page.h" in t:
    print("already done");  sys.exit(0)

OLD_TABS = """                    const char* const ptabs[3] = {"TUNE", "HOW IT WORKS", "CODE"};
                    if (live) gui::sub_tabs(ptabs, 3, pid.tab, DS.x);
"""
NEW_TABS = """                    const char* const ptabs[4] = {"TUNE", "HOW IT WORKS", "CODE", "SCORE"};
                    if (live) gui::sub_tabs(ptabs, 4, pid.tab, DS.x);
"""
OLD_BODY = """                    } else if (gui::code_panel(pid, cui, uced, *flight)) {            // typed code was built or switched: hand the flight code the new hooks
                        flight->set_user_hooks(uced.hooks<Flight::UserHooks>());
                    }
                    gui::pid_response_panel(pid, sim_time, ImGui::GetIO().DisplaySize.x, pid.tab == 2 ? 560.0f : 400.0f);
"""
NEW_BODY = """                    } else if (pid.tab == 2) {
                        if (gui::code_panel(pid, cui, uced, *flight)) flight->set_user_hooks(uced.hooks<Flight::UserHooks>());   // typed code was built or switched
                    } else if (gui::score_panel(sui, uced, qp, rs, imu_cfg, flight->params(), ImGui::GetIO().DisplaySize.x)) {
                        flight->set_user_hooks(uced.hooks<Flight::UserHooks>());    // the tests used the typed loops' memory: start them fresh
                    }
                    if (pid.tab != 3) gui::pid_response_panel(pid, sim_time, ImGui::GetIO().DisplaySize.x, pid.tab == 2 ? 560.0f : 400.0f);
"""
EDITS = [('#include "code_page.h"\n', '#include "code_page.h"\n#include "score_page.h"\n'),
         ("    gui::CodeUi cui;", "    gui::ScoreUi sui;                                       // the SCORE tab: last results\n    gui::CodeUi cui;"),
         (OLD_TABS, NEW_TABS), (OLD_BODY, NEW_BODY)]
bad = False
for old, new in EDITS:
    n = t.count(old)
    if n != 1:
        print(f"{f} : NOT changed. Expected 1 place for: {old.strip().splitlines()[0][:70]}  found {n}.");  bad = True
    else:
        t = t.replace(old, new)
if bad:
    print("Nothing was written (run piece 64d2 first).");  sys.exit(1)
shutil.copy(f, f + ".bak_scoreui01")
open(f, "w").write(t)
print(f"{f} : patched")
