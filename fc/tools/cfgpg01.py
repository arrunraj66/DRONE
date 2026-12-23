# cfgpg01.py: piece M5. gcs/gcs.cpp: the CONFIG page now lives in gcs/config_page.h. Checks first; changes nothing if an anchor is missing.
# Put libs/param_info.h, libs/param_file.h and gcs/config_page.h in place BEFORE running this.
import os, shutil, sys
gp = "gcs/gcs.cpp"
for f in ("libs/param_info.h", "libs/param_file.h", "gcs/config_page.h"):
    if not os.path.exists(f):
        print(f + " is missing: create it first"); sys.exit(1)
g = open(gp).read()
if "cfgui::config_page" in g:
    print("already patched"); sys.exit(0)
start = g.find("        if (shell.cur == 3) {\n        // ---------------- CONFIG:")
end = g.find("        if (shell.cur == 4) {")
inc = '#include "data_page.h"\n'
decl = "    dataui::State data_state;\n"
if start < 0 or end < start or g.count(inc) != 1 or g.count(decl) != 1:
    print("gcs.cpp is not the version I expected (is datapg01.py done?); nothing changed"); sys.exit(1)
shutil.copy(gp, gp + ".bak_cfgpg01")
g = g[:start] + "        if (shell.cur == 3) cfgui::config_page(config_state, link, ok, now, params_asked_at);\n\n" + g[end:]
g = g.replace(inc, inc + '#include "config_page.h"\n').replace(decl, decl + "    cfgui::State config_state;\n")
open(gp, "w").write(g)
print("patched gcs/gcs.cpp (old one saved as gcs.cpp.bak_cfgpg01)")
