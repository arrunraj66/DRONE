#!/usr/bin/env python3
# piece 37: the sensor graphs, drawn with ImPlot instead of by hand. Axes, numbers, a legend, and hovering
# to read a value all come free. The old hand-drawn boxes are gone.
# Safe: changes nothing unless every old text is found exactly once.
import sys, shutil
def patch(path, edits, tag="bak_piece37", done_mark=None):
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

patch("CMakeLists.txt", [
 ("  target_include_directories(imgui_lib PUBLIC third_party/imgui third_party/imgui/backends)\n",
  "  if(EXISTS ${CMAKE_SOURCE_DIR}/third_party/implot/implot.cpp)      # piece 37: the plotting add-on (MIT too)\n"
  "    target_sources(imgui_lib PRIVATE third_party/implot/implot.cpp third_party/implot/implot_items.cpp)\n"
  "  endif()\n"
  "  target_include_directories(imgui_lib PUBLIC third_party/imgui third_party/imgui/backends third_party/implot)\n"),
], done_mark="implot")

patch("viewer/flight_viewer.cpp", [
 ('#include "vehicle_panel.h"\n', '#include "vehicle_panel.h"\n#include "plots.h"\n'),
 ("    gui::init(win);                                 // the new panels (Dear ImGui)\n",
  "    gui::init(win);                                 // the new panels (Dear ImGui)\n"
  "    gui::plots_init();                              // and the graphs (ImPlot)\n"
  "    gui::plots_theme();\n"),
 ("    gui::shutdown();\n", "    gui::plots_shutdown();\n    gui::shutdown();\n"),
 # the two hand-drawn panels are replaced by one ImGui window holding two real plots
 ("        if (show_baro) {                            // the barometer panel, drawn in pixels on top of the picture\n",
  "        if (false) {                                // piece 37: the hand-drawn panels are gone, see the Sensors window\n"),
 ("        if (show_mag) {                             // the compass panel: heading error in degrees, last 20 s, range -10 to +10\n",
  "        if (false) {                                // piece 37: replaced by the Sensors window\n"),
 ("        gui::frame_begin();                             // the new panels go over the old menu\n",
  "        gui::frame_begin();                             // the new panels go over the old menu\n"
  "        if (show_baro || show_mag) {                    // the sensor graphs, in one window down the left\n"
  "            ImGui::SetNextWindowPos(ImVec2(16, (float)h - 16), ImGuiCond_Always, ImVec2(0, 1));\n"
  "            ImGui::SetNextWindowSize(ImVec2(430, 0), ImGuiCond_Always);\n"
  "            ImGui::Begin(\"Sensors\", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);\n"
  "            if (show_baro && !baro_pts.empty())\n"
  "                gui::sensor_plot(\"Height above the start\", &baro_pts[0].t, &baro_pts[0].truth, &baro_pts[0].reading,\n"
  "                                 (int)baro_pts.size(), (int)sizeof(BaroPt), sim_time, 20.0,\n"
  "                                 -1.5, 1.5, \"m\", \"really\", \"barometer\",\n"
  "                                 ImVec4(0.60f, 0.62f, 0.66f, 1), ImVec4(1.00f, 0.85f, 0.20f, 1));\n"
  "            if (show_mag && !mag_pts.empty())\n"
  "                gui::sensor_plot(\"Compass heading error\", &mag_pts[0].t, &mag_pts[0].err_raw, &mag_pts[0].err_cal,\n"
  "                                 (int)mag_pts.size(), (int)sizeof(MagPt), sim_time, 20.0,\n"
  "                                 -12, 12, \"deg\", \"raw\", \"calibrated\",\n"
  "                                 ImVec4(1.00f, 0.35f, 0.30f, 1), ImVec4(0.24f, 0.86f, 0.59f, 1));\n"
  "            ImGui::End();\n"
  "        }\n"),
], done_mark="plots.h")
