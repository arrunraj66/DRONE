# planui02.py: puts the simulated world behind the PLAN map and its warnings into the plan checks (piece M6a). Patches gcs/plan_page.h.
# Checks first; changes nothing if any anchor is missing or appears twice.
import shutil, sys
p = "gcs/plan_page.h"
s = open(p).read()
if "world_layer.h" in s:
    print("already patched"); sys.exit(0)
edits = [
 ('#include "plan.h"\n',
  '#include "plan.h"\n#include "plan_world.h"\n#include "world_layer.h"\n'),
 ('    char file[160] = "plans/plan.waypoints";\n',
  '    worldui::Layer world;                  // the simulated world (config/world.cfg), drawn behind the plan\n    char file[160] = "plans/plan.waypoints";\n'),
 ('    if (ImGui::SmallButton("fit view")) st.fit = true;\n',
  '    if (ImGui::SmallButton("fit view")) st.fit = true;\n'
  '    ImGui::SameLine();  ImGui::Checkbox("world", &st.world.show);\n'
  '    ImGui::SameLine();  if (ImGui::SmallButton("reload")) { worldui::reload(st.world);  st.fit = true; }\n'
  '    if (ImGui::IsItemHovered()) ImGui::SetTooltip("read %s again.  %s", st.world.path.c_str(), st.world.msg.c_str());\n'),
 ('    if (pf.circle_on) span = std::max(span, pf.radius * 1.15);\n',
  '    if (pf.circle_on) span = std::max(span, pf.radius * 1.15);\n'
  '    if (st.world.loaded && st.world.show) {                                // the view holds the whole simulated world too\n'
  '        for (const Box& b : st.world.w.solid.boxes) { grow(b.n0, b.e0);  grow(b.n1, b.e1); }\n'
  '        for (const Circle& c : st.world.w.nofly) grow(std::fabs(c.n) + c.r, std::fabs(c.e) + c.r);\n'
  '    }\n'),
 ('        st.fit = false;\n',
  '        st.fit = false;\n        worldui::draw(st.world);\n'),
 ('            bool bad = false;  for (const plan::Issue& is : issues) if (is.bad && is.item == (int)i) bad = true;\n            const double lx[2]',
  '            bool bad = false, warn = false;\n            for (const plan::Issue& is : issues) { if (is.bad && is.item == (int)i) bad = true;  if (!is.bad && is.item == (int)i) warn = true; }\n            const double lx[2]'),
 ('bad ? k.red : k.cyan', 'bad ? k.red : warn ? k.amber : k.cyan'),
 ('    ImGui::TextDisabled("click: add   Ctrl+click: insert   drag a point: move   right-click: remove   wheel: zoom");\n',
  '    ImGui::TextDisabled("%s", st.world.loaded || !st.world.tried ? "click: add   Ctrl+click: insert   drag a point: move   right-click: remove   wheel: zoom" : st.world.msg.c_str());\n'),
 ('    const std::vector<plan::Issue> issues = plan::check(st.plan);\n',
  '    if (!st.world.tried) worldui::reload(st.world);\n'
  '    std::vector<plan::Issue> issues = plan::check(st.plan);\n'
  '    if (st.world.loaded && st.world.show) { const std::vector<plan::Issue> w = plan::world_issues(st.plan, st.world.w);  issues.insert(issues.end(), w.begin(), w.end()); }\n'),
]
for a, b in edits:
    if s.count(a) != 1:
        print("plan_page.h is not the M4 version I expected (anchor not found exactly once):\n  " + a.strip()[:70] + "\nnothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_planui02")
for a, b in edits:
    s = s.replace(a, b)
open(p, "w").write(s)
print("patched gcs/plan_page.h (old one saved as gcs/plan_page.h.bak_planui02)")
