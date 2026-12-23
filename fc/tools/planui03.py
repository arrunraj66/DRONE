# planui03.py: puts the map tiles (maps/ folder) behind the PLAN map (piece M6b). Patches gcs/plan_page.h (the M6a version).
# Checks first; changes nothing if any anchor is missing or appears twice.
import shutil, sys
p = "gcs/plan_page.h"
s = open(p).read()
if "tile_layer.h" in s:
    print("already patched"); sys.exit(0)
edits = [
 ('#include "world_layer.h"\n',
  '#include "world_layer.h"\n#include "tile_layer.h"\n'),
 ('    worldui::Layer world;                  // the simulated world (config/world.cfg), drawn behind the plan\n',
  '    worldui::Layer world;                  // the simulated world (config/world.cfg), drawn behind the plan\n'
  '    tileui::Layer tiles;                   // map pictures from the maps/ folder, drawn behind everything\n'),
 ('    if (ImGui::IsItemHovered()) ImGui::SetTooltip("read %s again.  %s", st.world.path.c_str(), st.world.msg.c_str());\n',
  '    if (ImGui::IsItemHovered()) ImGui::SetTooltip("read %s again.  %s", st.world.path.c_str(), st.world.msg.c_str());\n'
  '    tileui::toolbar(st.tiles);\n'),
 ('        worldui::draw(st.world);\n',
  '        { bool known_o;  tileui::draw(st.tiles, drone_origin(s, known_o)); }\n        worldui::draw(st.world);\n'),
]
for a, b in edits:
    if s.count(a) != 1:
        print("plan_page.h is not the M6a version I expected (anchor not found exactly once):\n  " + a.strip()[:70] + "\nnothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_planui03")
for a, b in edits:
    s = s.replace(a, b)
open(p, "w").write(s)
print("patched gcs/plan_page.h (old one saved as gcs/plan_page.h.bak_planui03)")
