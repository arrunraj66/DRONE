# sens02.py: piece M7b. gcs/setup_page.h: the Sensors tab now shows live readings (gcs/sensor_panel.h); the sit-still test moves to a tab of its own.
# Checks first; changes nothing if an anchor is missing. Put libs/sensor_view.h and gcs/sensor_panel.h in place, and run tools/sens01.py, BEFORE this.
import os, shutil, sys
p = "gcs/setup_page.h"
for f in ("libs/sensor_view.h", "gcs/sensor_panel.h"):
    if not os.path.exists(f):
        print(f + " is missing: create it first"); sys.exit(1)
s = open(p).read()
if "sensorui::panel" in s:
    print("already patched"); sys.exit(0)
E = [
 ('#include "gcs_shell.h"\n', '#include "gcs_shell.h"\n#include "sensor_panel.h"\n'),
 ("inline void sensors_tab(State& st, const VehicleState& s, bool ok, double now) {", "inline void still_tab(State& st, const VehicleState& s, bool ok, double now) {"),
 ('        if (ImGui::BeginTabItem("Sensors")) { ImGui::BeginChild("##s");  sensors_tab(st, s, ok, now);  ImGui::EndChild();  ImGui::EndTabItem(); }\n',
  '        if (ImGui::BeginTabItem("Sensors")) { ImGui::BeginChild("##s");  sensorui::panel(link, ok, (uint64_t)(now * 1e6));  ImGui::EndChild();  ImGui::EndTabItem(); }\n'
  '        if (ImGui::BeginTabItem("Sit still")) { ImGui::BeginChild("##still");  still_tab(st, s, ok, now);  ImGui::EndChild();  ImGui::EndTabItem(); }\n'),
]
for a, b in E:
    if s.count(a) != 1:
        print("anchor not found exactly once:\n  " + a.strip()[:70] + "\n(is setup01.py done?) nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_sens02")
for a, b in E: s = s.replace(a, b)
open(p, "w").write(s)
print("patched gcs/setup_page.h")
