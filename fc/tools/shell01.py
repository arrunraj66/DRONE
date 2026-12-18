#!/usr/bin/env python3
# shell01.py: batch A of the new interface. Run from ~/drone_cube/fc:  python3 tools/shell01.py
# It changes viewer/pages.h, viewer/gui.h and viewer/flight_viewer.cpp. Every edit is checked first: if one cannot be placed,
# that file is left untouched and the line it was looking for is printed. A copy of each changed file is kept as <file>.bak_shell01.
import os, re, shutil, sys

def edit(path, ops):
    if not os.path.exists(path):
        print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ?)");  return False
    text = open(path).read();  notes = [];  n = 0
    for op in ops:
        kind = op[0]
        if kind == "sub":                                   # exact piece of text -> new text
            _, old, new = op
            if new in text: continue                        # done before (checked first: the old text may be part of the new)
            if old in text:
                if text.count(old) != 1: notes.append(f"found {text.count(old)} times (need 1): {old.strip()}");  continue
                text = text.replace(old, new);  n += 1
            else: notes.append(f"cannot find: {old.strip()}")
        elif kind == "after":                               # a new line after the line that contains the anchor
            _, anchor, new = op
            if new.strip().split("\n")[0].strip() in text: continue
            lines = text.split("\n");  hits = [i for i, l in enumerate(lines) if anchor in l]
            if len(hits) != 1: notes.append(f"line with '{anchor}' found {len(hits)} times (need 1)");  continue
            lines.insert(hits[0] + 1, new);  text = "\n".join(lines);  n += 1
        elif kind == "del":                                 # remove the line that contains the text (fine if it is already gone)
            lines = text.split("\n");  keep = [l for l in lines if op[1] not in l]
            if len(lines) - len(keep) > 1: notes.append(f"'{op[1]}' on {len(lines) - len(keep)} lines");  continue
            if len(keep) != len(lines): text = "\n".join(keep);  n += 1
        elif kind == "regex":                               # one whole line matching a pattern -> new lines (with the old indent as \1)
            _, pat, new, marker = op
            if marker in text: continue
            m = list(re.finditer(pat, text, re.M))
            if len(m) != 1: notes.append(f"pattern {pat} found {len(m)} times (need 1)");  continue
            text = text[:m[0].start()] + m[0].expand(new) + text[m[0].end():];  n += 1
    if notes:
        print(f"{path} : NOT changed");  [print("    " + x) for x in notes];  return False
    if n:
        shutil.copy(path, path + ".bak_shell01");  open(path, "w").write(text)
    print(f"{path} : {'patched (%d changes)' % n if n else 'already done'}");  return True

ok = os.path.exists("viewer/rail.h")
if not ok: print("viewer/rail.h is missing: create it first (the cat commands of this piece)")

ok &= edit("viewer/pages.h", [
    ("sub", "constexpr int N_PAGES = 4;",
     "constexpr int N_PAGES = 8;                  // 0 FLIGHT, 1 VEHICLE, 2 SENSORS, 3 HELP, 4 WORLD, 5 PID, 6 KALMAN, 7 HITL\n"
     "constexpr int RAIL_ORDER[N_PAGES] = {0, 1, 4, 2, 5, 6, 7, 3};      // the order on the side rail; the page numbers stay as they were\n"
     "inline int rail_pos(int page) {\n    for (int i = 0; i < N_PAGES; ++i) {\n        if (RAIL_ORDER[i] == page) return i;\n    }\n    return 0;\n}"),
    ("sub", 'static const char* n[N_PAGES] = {"FLIGHT", "VEHICLE", "SENSORS", "HELP"};',
     'static const char* n[N_PAGES] = {"FLIGHT", "VEHICLE", "SENSORS", "HELP", "WORLD", "PID", "KALMAN", "HITL"};'),
    ("sub", "dir = cur > prev ? 1 : -1;", "dir = rail_pos(cur) > rail_pos(prev) ? 1 : -1;"),
    ("sub", "void step(int d) { go(cur + d); }", "void step(int d) { go(RAIL_ORDER[((rail_pos(cur) + d) % N_PAGES + N_PAGES) % N_PAGES]); }"),
    ("sub", '{"F1", "old keyboard menu"}', '{"F4", "fold the side rail"}'),
    ("sub", '{"F2", "head-up display on / off"}', '{"F2", "HUD: auto / on / off"}'),
])
ok &= edit("viewer/gui.h", [
    ("after", "inline float& slide_dx()", "inline float& rail_w() { static float v = 0;  return v; }       // width of the side rail now; panels on the left start to its right"),
    ("sub", "pos.x + slide_dx()", "pos.x + slide_dx() + rail_w() * (1.0f - pivot.x)"),
    ("sub", "return 78.0f * fonts().scale;", "return 56.0f * fonts().scale;"),
])
ok &= edit("viewer/flight_viewer.cpp", [
    ("after", '#include "pages.h"', '#include "rail.h"'),
    ("sub", "gui::nav_bar(", "gui::rail_bar("),
    ("after", "bool show_hud = true, neon_scene = true;",
     "    int hud_mode = 0;                                       // F2: 0 = auto (shows when you start flying), 1 = always, 2 = never\n    bool hud_woken = false;                                 // auto mode: set when you fly, cleared by a restart"),
    ("sub", "if (pressed_once(GLFW_KEY_F2)) show_hud = !show_hud;",
     "if (pressed_once(GLFW_KEY_F2)) {\n                hud_mode = (hud_mode + 1) % 3;\n                std::printf(\"head-up display: %s\\n\", hud_mode == 0 ? \"auto (appears when you start flying)\" : hud_mode == 1 ? \"always on\" : \"off\");\n            }\n"
     "            if (sim_time < 0.05) hud_woken = false;                                // a restart hides the display again\n"
     "            if (flight->mode() != Flight::Mode::Stick || held(GLFW_KEY_J) || held(GLFW_KEY_L) || held(GLFW_KEY_I) || held(GLFW_KEY_K) ||\n"
     "                held(GLFW_KEY_U) || held(GLFW_KEY_O) || held(GLFW_KEY_Z) || held(GLFW_KEY_X)) hud_woken = true;      // a key on the stick, or take off, hold, land\n"
     "            show_hud = hud_mode == 1 || (hud_mode == 0 && hud_woken);"),
    ("after", "if (pressed_once(GLFW_KEY_F3)) neon_scene = !neon_scene;", "            if (pressed_once(GLFW_KEY_F4)) gui::rail_open() = !gui::rail_open();"),
    ("del", "if (pressed_once(GLFW_KEY_F1)) menu.visible = !menu.visible;"),
    ("del", "if (menu.visible) menu.draw(w, h);"),
    ("regex", r"^([ \t]*)\} else \{[ \t]*// ---- HELP[^\n]*",
     "\\1} else if (page >= 4) {                          // ---- WORLD, PID, KALMAN, HITL: planned pages\n\\1    gui::coming_page(page, DS.x);\n\\1} else {                                        // ---- HELP",
     "gui::coming_page("),
])
print("shell01: done" if ok else "shell01: some edits could not be placed (each file is all or nothing; fix the line it names, then run it again, finished edits are skipped)")
sys.exit(0 if ok else 1)
