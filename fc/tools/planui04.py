# planui04.py: puts the ground height (shading, height under the mouse, warnings) into the PLAN page (piece M6c). Patches gcs/plan_page.h (the M6b version).
# Checks first; changes nothing if any anchor is missing or appears twice.
import shutil, sys
p = "gcs/plan_page.h"
s = open(p).read()
if "terrain_layer.h" in s:
    print("already patched"); sys.exit(0)
edits = [
 ('#include "tile_layer.h"\n',
  '#include "tile_layer.h"\n#include "plan_terrain.h"\n#include "terrain_layer.h"\n'),
 ('    tileui::Layer tiles;                   // map pictures from the maps/ folder, drawn behind everything\n',
  '    tileui::Layer tiles;                   // map pictures from the maps/ folder, drawn behind everything\n'
  '    terrainui::Layer ground;               // ground heights (maps/terrain/terrain.asc): shading and warnings, off until ticked\n'),
 ('    tileui::toolbar(st.tiles);\n',
  '    tileui::toolbar(st.tiles);\n    terrainui::toolbar(st.ground);\n'),
 ('        { bool known_o;  tileui::draw(st.tiles, drone_origin(s, known_o)); }\n',
  '        { bool known_o;  const geo::Origin og = drone_origin(s, known_o);  tileui::draw(st.tiles, og);  terrainui::draw(st.ground, og); }\n'),
 ('    const plan::Estimate est = plan::estimate(st.plan, st.speed, st.climb);\n',
  '    if (st.ground.loaded && st.ground.show) {\n'
  '        bool known_g;  const std::vector<plan::Issue> t = plan::terrain_issues(st.plan, st.ground.g, drone_origin(s, known_g));\n'
  '        issues.insert(issues.end(), t.begin(), t.end());\n    }\n'
  '    const plan::Estimate est = plan::estimate(st.plan, st.speed, st.climb);\n'),
]
for a, b in edits:
    if s.count(a) != 1:
        print("plan_page.h is not the M6b version I expected (anchor not found exactly once):\n  " + a.strip()[:70] + "\nnothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_planui04")
for a, b in edits:
    s = s.replace(a, b)
open(p, "w").write(s)
print("patched gcs/plan_page.h (old one saved as gcs/plan_page.h.bak_planui04)")
