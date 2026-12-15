#!/usr/bin/env python3
# piece 30b: the Vehicle panel with sliders and readout cards. Safe: changes nothing unless every old text is found exactly once.
import sys, shutil
path = "viewer/flight_viewer.cpp"
s = open(path).read()
if "gui::vehicle_panel" in s:
    print(path, ": already applied, skipped"); sys.exit(0)
edits = [
 ('#include "gui.h"\n', '#include "gui.h"\n#include "vehicle_panel.h"\n'),
 ("    auto apply_vehicle = [&]() {\n        knobs.sanitize();\n        if (menu.selected().value == &knobs.max_rpm && knobs_prev.max_rpm > 0)",
  "    auto apply_vehicle = [&](const double* changed, bool say) {\n        knobs.sanitize();\n        if (changed == &knobs.max_rpm && knobs_prev.max_rpm > 0)"),
 ("        const double tw = 4 * knobs.max_thrust_n / (knobs.mass_kg * 9.80665);\n        std::printf(\"vehicle: arm",
  "        const double tw = 4 * knobs.max_thrust_n / (knobs.mass_kg * 9.80665);\n        if (say) std::printf(\"vehicle: arm"),
 ("apply_vehicle();      // new vehicle numbers first",
  "apply_vehicle(menu.selected().value, true);      // new vehicle numbers first"),
 ("        bool now_down = glfwGetKey(win, key) == GLFW_PRESS;\n",
  "        bool now_down = !ImGui::GetIO().WantTextInput && glfwGetKey(win, key) == GLFW_PRESS;   // not while a number is being typed into a panel\n"),
 ("    auto held = [&](int key) { return glfwGetKey(win, key) == GLFW_PRESS; };",
  "    auto held = [&](int key) { return !ImGui::GetIO().WantTextInput && glfwGetKey(win, key) == GLFW_PRESS; };"),
 ("        gui::hello_panel();\n",
  "        {\n"
  "            const gui::Event ev = gui::vehicle_panel(knobs, knobs_file, fp.hover_throttle);\n"
  "            if (ev.reset) { knobs = knobs_file;  apply_vehicle(nullptr, true);  restart(); }\n"
  "            else if (ev.changed) { apply_vehicle(ev.changed, ev.released);  restart(); }\n"
  "        }\n"),
]
for old, new in edits:
    n = s.count(old)
    if n != 1:
        print(path, ": expected 1 match, found", n, "for:", old[:60].replace("\n", " ")); sys.exit(1)
for old, new in edits: s = s.replace(old, new)
shutil.copy(path, path + ".bak_piece30b")
open(path, "w").write(s)
print(path, ": patched (backup", path + ".bak_piece30b)")
