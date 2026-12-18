#!/usr/bin/env python3
# worldpage01.py: piece 52, the WORLD page: tabs ENVIRONMENT (the World window) and OBJECTS (the Objects window), both moved onto the page.
# Run from ~/drone_cube/fc after drones01.py:  python3 tools/worldpage01.py
# Changes viewer/world_panel.h, viewer/props_panel.h, viewer/rail.h and viewer/flight_viewer.cpp. Every edit is checked first, a file is changed
# all or nothing, a copy is kept as <file>.bak_worldpage01.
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
        elif kind == "after":                               # new lines after the line that contains the anchor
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
        shutil.copy(path, path + ".bak_worldpage01");  open(path, "w").write(text)
    print(f"{path} : {'patched (%d changes)' % n if n else 'already done'}");  return True

ok = True
# the two floating windows learn a "docked" mode: placed like the other panels, open, and clear of the rail
ok &= edit("viewer/world_panel.h", [
    ("sub", "inline bool world_panel(WorldUi& u, bool& neon, const char* status, bool alert) {",
            "inline bool world_panel(WorldUi& u, bool& neon, const char* status, bool alert, bool docked = false) {"),
    ("sub", "ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - 16, io.DisplaySize.y - 16), ImGuiCond_FirstUseEver, ImVec2(1, 1));",
            "if (!docked) ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - 16, io.DisplaySize.y - 16), ImGuiCond_FirstUseEver, ImVec2(1, 1));"),
    ("sub", "ImGui::SetNextWindowSize(ImVec2(320, 0), ImGuiCond_FirstUseEver);", "if (!docked) ImGui::SetNextWindowSize(ImVec2(320, 0), ImGuiCond_FirstUseEver);"),
    ("sub", "ImGui::SetNextWindowCollapsed(true, ImGuiCond_FirstUseEver);", "if (!docked) ImGui::SetNextWindowCollapsed(true, ImGuiCond_FirstUseEver);"),
    ("sub", 'ImGui::Begin("World", nullptr, ImGuiWindowFlags_NoResize);',
            'if (docked) panel_begin("ENVIRONMENT", ImVec2(24, top_margin()), ImVec2(0, 0), 420);\n    else ImGui::Begin("World", nullptr, ImGuiWindowFlags_NoResize);'),
])
ok &= edit("viewer/props_panel.h", [
    ("sub", "inline void props_panel(std::vector<Prop>& ps, PropsUi& ui, Vec3 drone, const std::string& path) {",
            "inline void props_panel(std::vector<Prop>& ps, PropsUi& ui, Vec3 drone, const std::string& path, bool docked = false) {"),
    ("sub", "ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - 16, io.DisplaySize.y - 52), ImGuiCond_FirstUseEver, ImVec2(1, 1));",
            "if (!docked) ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - 16, io.DisplaySize.y - 52), ImGuiCond_FirstUseEver, ImVec2(1, 1));"),
    ("sub", "ImGui::SetNextWindowSize(ImVec2(340, 0), ImGuiCond_FirstUseEver);", "if (!docked) ImGui::SetNextWindowSize(ImVec2(340, 0), ImGuiCond_FirstUseEver);"),
    ("sub", "ImGui::SetNextWindowCollapsed(true, ImGuiCond_FirstUseEver);", "if (!docked) ImGui::SetNextWindowCollapsed(true, ImGuiCond_FirstUseEver);"),
    ("sub", 'ImGui::Begin("Objects", nullptr, ImGuiWindowFlags_NoResize);',
            'if (docked) panel_begin("OBJECTS", ImVec2(24, top_margin()), ImVec2(0, 0), 440);\n    else ImGui::Begin("Objects", nullptr, ImGuiWindowFlags_NoResize);'),
])
ok &= edit("viewer/rail.h", [        # WORLD is a real page now (only PID, KALMAN and HITL are still "coming soon")
    ("sub", "soon = p >= 4;", "soon = p >= 5;"),
    ("sub", "The pages that do are FLIGHT, VEHICLE, SENSORS and HELP.", "The pages that do are FLIGHT, VEHICLE, WORLD, SENSORS and HELP."),
])
ok &= edit("viewer/flight_viewer.cpp", [
    ("after", "int sub_vehicle = 0, sub_sensors = 0;", "    int sub_world = 0;                                      // the tab that is open inside the WORLD page"),
    ("regex", r"^([ \t]*)\} else if \(page >= 4\) \{[^\n]*\n[ \t]*gui::coming_page\(page, DS\.x\);\n",
     "\\1} else if (page == 4) {                          // ---- WORLD: the town and the weather, the movable objects (the editor comes next)\n"
     "\\1    const char* const wtabs[3] = {\"ENVIRONMENT\", \"OBJECTS\", \"EDITOR\"};\n"
     "\\1    if (live) gui::sub_tabs(wtabs, 3, sub_world, DS.x);\n"
     "\\1    if (sub_world == 0 && gui::world_panel(wui, neon_scene, world_status, world_warn[0] != 0, true) && live) restart();      // the town on or off restarts the run\n"
     "\\1    if (sub_world == 1) gui::props_panel(props, pui, s.pos, props_path, true);\n"
     "\\1    if (sub_world == 2) gui::coming_page(4, DS.x);\n"
     "\\1} else if (page >= 5) {                          // ---- PID, KALMAN, HITL: planned pages\n"
     "\\1    gui::coming_page(page, DS.x);\n", "wtabs[3]"),
    ("sub", "if (gui::world_panel(wui, neon_scene, world_status, world_warn[0] != 0)) restart();",
            "// (the World settings are on the WORLD page now)"),
    ("sub", "gui::props_panel(props, pui, s.pos, props_path);",
            "if (!(pager.cur == 4 && sub_world == 1)) pui.drive = pui.turn = 0;      // the rover only drives while its buttons are on the screen"),
])
print("worldpage01: done" if ok else "worldpage01: some edits could not be placed (each file is all or nothing; fix the line it names, then run it again)")
sys.exit(0 if ok else 1)
