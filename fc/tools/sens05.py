# sens05.py: piece M7c. gcs/setup_page.h: the Sensors tab uses the new panel (graphs, several IMUs). Checks first; changes nothing if an anchor
# is missing. Put the new gcs/sensor_panel.h in place, and run tools/sens04.py and tools/sens02.py, BEFORE this.
import shutil, sys
p = "gcs/setup_page.h"
s = open(p).read()
if "st.sens" in s:
    print("already patched"); sys.exit(0)
E = [("    preflight::StillTest still;\n", "    preflight::StillTest still;\n    sensorui::State sens;                                 // the graphs of the Sensors tab\n"),
     ("sensorui::panel(link, ok, (uint64_t)(now * 1e6));", "sensorui::panel(st.sens, link, ok, (uint64_t)(now * 1e6), now);")]
for a, b in E:
    if s.count(a) != 1:
        print("anchor not found exactly once:\n  " + a.strip()[:70] + "\n(is sens02.py done?) nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_sens05")
for a, b in E: s = s.replace(a, b)
open(p, "w").write(s)
print("patched gcs/setup_page.h")
