#!/usr/bin/env python3
# propcat02.py: piece 62b, the propeller picker in the BUILD tab (viewer/build_page.h only). Run from ~/drone_cube/fc:  python3 tools/propcat02.py
# All-or-nothing: every change is checked first (the old text must be found exactly once). A copy is kept as viewer/build_page.h.bak_propcat02.
# Safe to run twice. Needs pieces 61b and 62a first.
import os, shutil, sys

path = "viewer/build_page.h"
ops = [
(r'''#include "payload.h"
''', r'''#include "payload.h"
#include "prop_catalogue.h"
''', '#include "prop_catalogue.h"'),
(r'''    int a_cmin = 0, a_cmax = 0;
''', r'''    int a_cmin = 0, a_cmax = 0;
    parts::PropDb props;  std::string prop_id;                                   // the propeller catalogue (piece 62b); empty prop_id = your own mass number
''', "parts::PropDb props;"),
(r'''    if (u.problem.empty() && !u.rel.load(u.parts_dir)) u.problem = u.rel.error;
''', r'''    if (u.problem.empty() && !u.rel.load(u.parts_dir)) u.problem = u.rel.error;
    if (u.problem.empty() && !u.props.load(u.parts_dir)) u.problem = u.props.error;
''', "u.props.load"),
(r'''        num_box("One propeller", &in.prop_mass_g, 1, 0, 500, "%.0f g");
''', r'''        {   const int pri = u.props.find(u.prop_id);
            const parts::Propeller pr = pri >= 0 ? u.props.at((size_t)pri) : parts::Propeller();
            ImGui::TextDisabled("Propeller (size and mass only: thrust and power still come from the motor's test table)");
            ImGui::SetNextItemWidth(-FLT_MIN);
            if (ImGui::BeginCombo("##prop", pri >= 0 ? (pr.maker + " " + pr.model).c_str() : "(my own mass number)")) {
                if (ImGui::Selectable("(my own mass number)", pri < 0)) u.prop_id.clear();
                for (size_t r = 0; r < u.props.size(); ++r) {
                    const parts::Propeller x = u.props.at(r);
                    if (ImGui::Selectable((x.maker + " " + x.model).c_str(), x.id == u.prop_id)) { u.prop_id = x.id;  if (x.mass_g > 0) in.prop_mass_g = x.mass_g; }
                }
                ImGui::EndCombo();
            }
            if (pri >= 0) {
                ImGui::TextColored(C.cyan, "%.1f inch, pitch %.1f, %.0f blades, %s", pr.diameter_in, pr.pitch_in, pr.blades, pr.material.empty() ? "material not listed" : pr.material.c_str());
                ImGui::TextDisabled("source: %s", pr.source.c_str());
                if (pr.mass_g < 0) ImGui::TextColored(red, "its mass is not known: type one below");
            }
        }
        num_box("One propeller (mass)", &in.prop_mass_g, 1, 0, 500, "%.1f g");
''', 'ImGui::BeginCombo("##prop"'),
(r'''        ImGui::PopFont();
        if (!o.missing.empty()) {
''', r'''        ImGui::PopFont();
        {   // the propeller (piece 62b): how fast the tips move at full throttle, and which prop the motor's test numbers belong to
            const int pri = u.props.find(u.prop_id);
            const parts::Motor* bm = u.lib.db.motor(in.motor_id);
            if (pri >= 0 && can) {
                const parts::Propeller pr = u.props.at((size_t)pri);
                ImGui::PushFont(fonts().mono, ImGui::GetStyle().FontSizeBase);
                ImGui::TextColored(C.cyan, "tip speed     %.0f m/s at %.0f rpm", parts::tip_speed_mps(pr.diameter_in, k.max_rpm), k.max_rpm);
                ImGui::PopFont();
                for (auto& w : parts::prop_warnings(pr, k.max_rpm)) ImGui::TextColored(red, "- %s", w.c_str());
            }
            if (bm && !bm->prop.empty()) {
                ImGui::PushTextWrapPos(0);
                ImGui::TextDisabled("The motor's thrust and power numbers were measured with: %s%s", bm->prop.c_str(), pri >= 0 ? ". Your pick changes the mass and the tip speed only." : ".");
                ImGui::PopTextWrapPos();
            }
        }
        if (!o.missing.empty()) {
''', "tip speed     %.0f m/s"),
]
if not os.path.exists(path):
    print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ? did you run pieces 61b and 62a first ?)");  sys.exit(1)
text = open(path).read()
new = text
for old, rep, marker in ops:
    if marker in new:
        print(f"'{marker[:40]}' already done");  continue
    if new.count(old) != 1:
        print(f"NOT changed. The text to replace was found {new.count(old)} times, need 1:\n   {old.strip()[:90]}");  sys.exit(1)
    new = new.replace(old, rep)
if new == text:
    print("nothing to do")
else:
    shutil.copy(path, path + ".bak_propcat02")
    open(path, "w").write(new)
    print(f"{path} : patched")
print("propcat02: done")
