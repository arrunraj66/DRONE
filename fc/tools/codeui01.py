#!/usr/bin/env python3
# codeui01.py: piece 64d2, puts the CODE tab on the PID page. Run from ~/drone_cube/fc:  python3 tools/codeui01.py
# Needs viewer/code_page.h in place first, and pieces 64a to 64d1. Check-first and all-or-nothing: nothing is written unless
# every change is found exactly once. Copies are kept as <file>.bak_codeui01. Safe to run twice.
import os, shutil, sys

if not os.path.exists("viewer/code_page.h"):
    print("viewer/code_page.h : NOT FOUND (write it first, then run this)");  sys.exit(1)

PAGE_OLD = """                    const char* const ptabs[2] = {"TUNE", "HOW IT WORKS"};
                    if (live) gui::sub_tabs(ptabs, 2, pid.tab, DS.x);
                    if (pid.tab == 0) {
                        Params live_p = flight->params();
                        if (gui::pid_tune_panel(pid, live_p)) { flight->set_params(live_p);  fp.rate = live_p.rate;  fp.att = live_p.att; }
                    } else {
                        gui::pid_how_panel(pid, flight->params());
                    }
                    gui::pid_response_panel(pid, sim_time, ImGui::GetIO().DisplaySize.x);
"""
PAGE_NEW = """                    const char* const ptabs[3] = {"TUNE", "HOW IT WORKS", "CODE"};
                    if (live) gui::sub_tabs(ptabs, 3, pid.tab, DS.x);
                    if (pid.tab == 0) {
                        Params live_p = flight->params();
                        if (gui::pid_tune_panel(pid, live_p)) { flight->set_params(live_p);  fp.rate = live_p.rate;  fp.att = live_p.att; }
                    } else if (pid.tab == 1) {
                        gui::pid_how_panel(pid, flight->params());
                    } else if (gui::code_panel(pid, cui, uced, *flight)) {            // typed code was built or switched: hand the flight code the new hooks
                        flight->set_user_hooks(uced.hooks<Flight::UserHooks>());
                    }
                    gui::pid_response_panel(pid, sim_time, ImGui::GetIO().DisplaySize.x, pid.tab == 2 ? 560.0f : 400.0f);
"""
# file, old, new
EDITS = [
    ("viewer/flight_viewer.cpp", '#include "pid_page.h"\n', '#include "pid_page.h"\n#include "code_page.h"\n'),
    ("viewer/flight_viewer.cpp", "    auto restart = [&]() {                          // new world,",
     '    usercode::Editor uced(REPO_DIR, std::string(REPO_DIR) + "/user");      // your typed loops (piece 64d)\n    uced.load_all();\n'
     "    auto restart = [&]() {                          // new world,"),
    ("viewer/flight_viewer.cpp", "        flight = std::make_unique<Flight>(fp);\n",
     "        flight = std::make_unique<Flight>(fp);\n        flight->set_user_hooks(uced.hooks<Flight::UserHooks>());       // typed code stays in after a restart\n"),
    ("viewer/flight_viewer.cpp", "    gui::PidUi pid;", "    gui::CodeUi cui;                                        // the CODE tab: which loop, cursor\n    gui::PidUi pid;"),
    ("viewer/flight_viewer.cpp", PAGE_OLD, PAGE_NEW),
    ("viewer/pid_page.h", "inline void pid_response_panel(PidUi& u, double now, float screen_w) {",
     "inline void pid_response_panel(PidUi& u, double now, float screen_w, float left_w = 400) {"),
    ("viewer/pid_page.h", "/ sc - 400.0f - 90.0f", "/ sc - left_w - 90.0f"),
    ("CMakeLists.txt", "target_link_libraries(flight_viewer hal_sim flight ${GLFW_LIB} OpenGL::GL imgui_lib)\n",
     "target_link_libraries(flight_viewer hal_sim flight ${GLFW_LIB} OpenGL::GL imgui_lib ${CMAKE_DL_LIBS})\n"
     '  target_compile_definitions(flight_viewer PRIVATE REPO_DIR=\\"${CMAKE_SOURCE_DIR}\\")\n'),
]
DONE_MARK = {"viewer/flight_viewer.cpp": "code_page.h", "viewer/pid_page.h": "left_w", "CMakeLists.txt": "flight_viewer PRIVATE REPO_DIR"}

texts, bad = {}, False
for f in DONE_MARK:
    try:
        texts[f] = open(f).read()
    except OSError:
        print(f"{f} : NOT FOUND (are you in ~/drone_cube/fc ?)");  sys.exit(1)
if all(DONE_MARK[f] in texts[f] for f in DONE_MARK):
    print("already done");  sys.exit(0)
if any(DONE_MARK[f] in texts[f] for f in DONE_MARK):
    print("PARTLY done already: some files have the change and some do not. Nothing written. Restore the .bak_codeui01 copies and tell me.");  sys.exit(1)
new = dict(texts)
for f, old, nw in EDITS:
    n = new[f].count(old)
    if n != 1:
        print(f"{f} : NOT changed. Expected 1 place for: {old.strip().splitlines()[0][:70]}  found {n}.");  bad = True
    else:
        new[f] = new[f].replace(old, nw)
if bad:
    print("Nothing was written.");  sys.exit(1)
for f in DONE_MARK:
    shutil.copy(f, f + ".bak_codeui01")
    open(f, "w").write(new[f])
    print(f"{f} : patched")
