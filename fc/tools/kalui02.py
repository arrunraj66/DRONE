#!/usr/bin/env python3
# kalui02.py: piece 64f2b. The KALMAN page: no longer "coming soon"; records truth vs estimates every tick.
import shutil, sys
P = [
("viewer/rail.h", [
 ("soon = p >= 6;", "soon = p >= 7;"),
]),
("viewer/flight_viewer.cpp", [
 ('#include "score_page.h"\n', '#include "score_page.h"\n#include "kalman_page.h"\n'),
 ("    gui::CodeUi cui;                                        // the CODE tab: which loop, cursor\n",
  "    gui::CodeUi cui;                                        // the CODE tab: which loop, cursor\n    gui::KalUi kal;                                         // the KALMAN page: truth against the estimates\n"),
 ("flight->params().att);\n#ifdef HAVE_MAVLINK",
  "flight->params().att);\n            gui::kal_record(kal, sim_time + LOOP, hal->sim().s.q, *flight);\n#ifdef HAVE_MAVLINK"),
 ("                } else if (page >= 6) {                          // ---- PID, KALMAN, HITL: planned pages\n",
  "                } else if (page == 6) {                          // ---- KALMAN: truth against the estimates\n                    gui::kalman_panel(kal, *flight, sim_time, ImGui::GetIO().DisplaySize.x);\n                } else if (page >= 7) {                          // ---- HITL: planned page\n"),
]),
]
for f, pairs in P:
    t = open(f).read()
    if "kalman_page.h" in t or ("rail.h" in f and "soon = p >= 7;" in t): print("already done:", f); continue
    for o, n in pairs:
        if t.count(o) != 1: print("NOT FOUND:", f, repr(o[:60])); sys.exit(1)
    for o, n in pairs: t = t.replace(o, n)
    shutil.copy(f, f + ".bak_kalui02"); open(f, "w").write(t); print("patched", f)
