# planui05.py: puts the airport rings and their warnings into the PLAN page (piece M6d). Patches gcs/plan_page.h (the M6c version).
# Checks first; changes nothing if any anchor is missing or appears twice.
import shutil, sys
p = "gcs/plan_page.h"
s = open(p).read()
if "airspace_layer.h" in s:
    print("already patched"); sys.exit(0)
edits = [
 ('#include "terrain_layer.h"\n',
  '#include "terrain_layer.h"\n#include "plan_airspace.h"\n#include "airspace_layer.h"\n'),
 ('    terrainui::Layer ground;               // ground heights (maps/terrain/terrain.asc): shading and warnings, off until ticked\n',
  '    terrainui::Layer ground;               // ground heights (maps/terrain/terrain.asc): shading and warnings, off until ticked\n'
  '    airui::Layer airports;                 // airport rings from config/airports.cfg: rings and warnings, off until ticked\n'),
 ('    terrainui::toolbar(st.ground);\n',
  '    terrainui::toolbar(st.ground);\n    airui::toolbar(st.airports);\n'),
 ('terrainui::draw(st.ground, og); }\n',
  'terrainui::draw(st.ground, og);  airui::draw(st.airports, og); }\n'),
 ('    const plan::Estimate est = plan::estimate(st.plan, st.speed, st.climb);\n',
  '    if (airui::active(st.airports)) {\n'
  '        bool known_a;  const std::vector<plan::Issue> t = plan::airspace_issues(st.plan, st.airports.ap.list, drone_origin(s, known_a));\n'
  '        issues.insert(issues.end(), t.begin(), t.end());\n    }\n'
  '    const plan::Estimate est = plan::estimate(st.plan, st.speed, st.climb);\n'),
]
for a, b in edits:
    if s.count(a) != 1:
        print("plan_page.h is not the M6c version I expected (anchor not found exactly once):\n  " + a.strip()[:70] + "\nnothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_planui05")
for a, b in edits:
    s = s.replace(a, b)
open(p, "w").write(s)
print("patched gcs/plan_page.h (old one saved as gcs/plan_page.h.bak_planui05)")
