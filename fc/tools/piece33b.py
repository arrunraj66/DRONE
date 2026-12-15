#!/usr/bin/env python3
# piece 33b: a Battery section in the Vehicle panel. Fit a pack with one click, turn its numbers, and watch
# the volts, the amps and what is left of the charge while you fly.
# Safe: changes nothing unless every old text is found exactly once.
import sys, shutil
def patch(path, edits, tag="bak_piece33b", done_mark=None):
    s = open(path).read()
    if done_mark and done_mark in s:
        print(path, ": already applied, skipped"); return
    for old, new in edits:
        n = s.count(old)
        if n != 1:
            print(path, ": expected 1 match, found", n, "for:", old[:60].replace("\n", " ")); sys.exit(1)
    for old, new in edits: s = s.replace(old, new)
    shutil.copy(path, path + "." + tag)
    open(path, "w").write(s)
    print(path, ": patched (backup", path + "." + tag + ")")

patch("libs/vehicle_knobs.h", [
 ("    double drag_body_cda = 0, drag_rotor = 0, drag_rot = 0;\n",
  "    double drag_body_cda = 0, drag_rotor = 0, drag_rot = 0;\n"
  "    double batt_cells = 0, batt_capacity_ah = 5, batt_resistance_ohm = 0.03, batt_watts_per_newton = 12;   // 0 cells = no pack\n"),
 ("        drag_body_cda = std::max(drag_body_cda, 0.0);  drag_rotor = std::max(drag_rotor, 0.0);  drag_rot = std::max(drag_rot, 0.0);\n",
  "        drag_body_cda = std::max(drag_body_cda, 0.0);  drag_rotor = std::max(drag_rotor, 0.0);  drag_rot = std::max(drag_rot, 0.0);\n"
  "        batt_cells = std::clamp(std::round(batt_cells), 0.0, 14.0);          // a pack has a whole number of cells\n"
  "        batt_capacity_ah = std::clamp(batt_capacity_ah, 0.1, 100.0);\n"
  "        batt_resistance_ohm = std::clamp(batt_resistance_ohm, 0.0, 1.0);\n"
  "        batt_watts_per_newton = std::clamp(batt_watts_per_newton, 1.0, 100.0);\n"),
 ("    k.drag_body_cda = qp.drag_body_cda;  k.drag_rotor = qp.drag_rotor;  k.drag_rot = qp.drag_rot;\n",
  "    k.drag_body_cda = qp.drag_body_cda;  k.drag_rotor = qp.drag_rotor;  k.drag_rot = qp.drag_rot;\n"
  "    if (qp.battery.cells > 0) {            // only take the pack from the file if the file actually fitted one\n"
  "        k.batt_cells = qp.battery.cells;  k.batt_capacity_ah = qp.battery.capacity_ah;\n"
  "        k.batt_resistance_ohm = qp.battery.resistance_ohm;  k.batt_watts_per_newton = qp.battery.watts_per_newton;\n"
  "    }\n"),
 ("    p.drag_body_cda = k.drag_body_cda;  p.drag_rotor = k.drag_rotor;  p.drag_rot = k.drag_rot;\n",
  "    p.drag_body_cda = k.drag_body_cda;  p.drag_rotor = k.drag_rotor;  p.drag_rot = k.drag_rot;\n"
  "    p.battery.cells = k.batt_cells;      // 0 cells means no pack, and the drone flies as if it had endless power\n"
  "    p.battery.capacity_ah = k.batt_capacity_ah;\n"
  "    p.battery.resistance_ohm = k.batt_resistance_ohm;\n"
  "    p.battery.watts_per_newton = k.batt_watts_per_newton;\n"),
], done_mark="batt_cells")

patch("viewer/vehicle_panel.h", [
 ("// What the Vehicle panel tells the viewer after one frame.\n",
  "// What the drone is doing right now, for the panel to show. All of it comes straight from the simulator.\n"
  "struct Live {\n"
  "    double volts = 0, amps = 0;          // what the battery reads, and what the motors are pulling out of it\n"
  "    double charge_ah = 0, capacity_ah = 0;   // what is left in the pack, and what it holds when full\n"
  "};\n"
  "\n"
  "// What the Vehicle panel tells the viewer after one frame.\n"),
 ('    if (tw < 1) ImGui::TextColored(red, "Cannot lift off");\n'
  '    else        ImGui::TextColored(green, "Can lift off");\n',
  '    if (tw < 1) ImGui::TextColored(red, "Cannot lift off");\n'
  '    else        ImGui::TextColored(green, "Can lift off");\n'
  '    if (k.batt_cells > 0 && live.capacity_ah > 0) {        // the pack, live, where it can always be seen\n'
  '        const double left = 100 * live.charge_ah / live.capacity_ah;\n'
  '        const bool flat = left < 20 || live.volts < k.batt_cells * 4.2 * 0.78;\n'
  '        ImGui::Separator();\n'
  '        ImGui::TextColored(flat ? red : white, "%.1f V   %.1f A   %.0f %% left", live.volts, live.amps, left);\n'
  '        ImGui::ProgressBar((float)(left / 100), ImVec2(-FLT_MIN, 6), "");\n'
  '        if (live.amps > 0.01) ImGui::TextDisabled("about %.0f min left at this rate", 60 * live.charge_ah / live.amps);\n'
  '    }\n'),
 ("inline Event vehicle_panel(VehicleKnobs& k, const VehicleKnobs& file, double hover_throttle) {",
  "inline Event vehicle_panel(VehicleKnobs& k, const VehicleKnobs& file, double hover_throttle, const Live& live = Live{}) {"),
 ('    if (ImGui::CollapsingHeader("Drag")) {\n',
  '    if (ImGui::CollapsingHeader("Battery")) {\n'
  '        bool fitted = k.batt_cells > 0;\n'
  '        if (ImGui::Checkbox("Fit a pack", &fitted)) {\n'
  '            k.batt_cells = fitted ? (file.batt_cells > 0 ? file.batt_cells : 4) : 0;\n'
  '            ev.changed = &k.batt_cells;  ev.released = true;\n'
  '        }\n'
  '        if (fitted) {\n'
  '            knob(ev, "Cells in series",   &k.batt_cells,            file.batt_cells,            1, 12, "%.0f S");\n'
  '            knob(ev, "Capacity",          &k.batt_capacity_ah,      file.batt_capacity_ah,      0.5, 30, "%.1f Ah");\n'
  '            knob(ev, "Pack resistance",   &k.batt_resistance_ohm,   file.batt_resistance_ohm,   0.0, 0.3, "%.3f ohm");\n'
  '            knob(ev, "Watts per newton",  &k.batt_watts_per_newton, file.batt_watts_per_newton, 3, 40, "%.0f W/N");\n'
  '        } else {\n'
  '            ImGui::TextDisabled("no pack: endless power, and one hover throttle for ever");\n'
  '        }\n'
  '    }\n'
  '    if (ImGui::CollapsingHeader("Drag")) {\n'),
], done_mark="Fit a pack")

patch("viewer/flight_viewer.cpp", [
 ("            const gui::Event ev = gui::vehicle_panel(knobs, knobs_file, fp.hover_throttle);",
  "            gui::Live live;\n"
  "            live.volts = hal->sim().volts();  live.amps = hal->sim().amps();\n"
  "            live.charge_ah = std::max(0.0, hal->sim().s.charge_ah);  live.capacity_ah = qp.battery.capacity_ah;\n"
  "            const gui::Event ev = gui::vehicle_panel(knobs, knobs_file, fp.hover_throttle, live);"),
], done_mark="gui::Live live")
