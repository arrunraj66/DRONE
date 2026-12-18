#!/usr/bin/env python3
# worldpage02.py: piece 54, the EDITOR tab of the WORLD page (top-down map, place / select / drag / resize / delete, Save world.cfg).
# Run from ~/drone_cube/fc after worldpage01.py:  python3 tools/worldpage02.py
# Changes viewer/flight_viewer.cpp only. Every edit is checked first, the file is changed all or nothing, a copy is kept as <file>.bak_worldpage02.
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
        shutil.copy(path, path + ".bak_worldpage02");  open(path, "w").write(text)
    print(f"{path} : {'patched (%d changes)' % n if n else 'already done'}");  return True

ok = edit("viewer/flight_viewer.cpp", [
    ("after", '#include "world_panel.h"', '#include "world_page.h"'),
    ("after", "    World world;",
     "    gui::WorldEditUi wed;                                   // the EDITOR tab: tool, selection, map camera\n"
     "    std::string world_path;                                 // where Save writes the world\n"
     "    {   std::string p = argc > 1 ? argv[1] : CFG_PATH;  const size_t sl = p.find_last_of('/');\n"
     "        world_path = (sl == std::string::npos ? std::string() : p.substr(0, sl + 1)) + \"world.cfg\";  }"),
    ("after", "glfwGetFramebufferSize(win, &w, &h);",
     "        if (pager.cur == 4 && sub_world == 2) gui::world_editor_camera(wed, cam, (double)w / (double)h);      // the map: straight down from above"),
    ("sub", "wd::draw_props(props, pui.sel,",
     "if (pager.cur == 4 && sub_world == 2) gui::world_editor_overlay(wed, world, glfwGetTime());      // outlines, selection, mouse point\n        wd::draw_props(props, pui.sel,"),
    ("sub", "if (sub_world == 2) gui::coming_page(4, DS.x);",
     "if (sub_world == 2) {\n"
     "                        gui::world_editor_mouse(wed, world, live);\n"
     "                        gui::world_editor_panel(wed, world, world_path, wui.on, s.pos.x, s.pos.y);\n"
     "                    }"),
])
print("worldpage02: done" if ok else "worldpage02: some edits could not be placed (the file is untouched; fix the line it names, then run it again)")
sys.exit(0 if ok else 1)
