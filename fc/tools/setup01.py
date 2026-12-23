# setup01.py: piece M7. gcs/gcs.cpp: the SETUP page is now gcs/setup_page.h (checklist, failsafes, sit-still test). Checks first; changes nothing
# if an anchor is missing. Put libs/preflight.h and gcs/setup_page.h in place, and run tools/mavui01.py, BEFORE this.
import os, shutil, sys
gp = "gcs/gcs.cpp"
for f in ("libs/preflight.h", "gcs/setup_page.h"):
    if not os.path.exists(f):
        print(f + " is missing: create it first"); sys.exit(1)
g = open(gp).read()
if "setupui::setup_page" in g:
    print("already patched"); sys.exit(0)
start = g.find("        if (shell.cur == 2) {\n        // ---------------- SETUP: later")
end = g.find("        if (shell.cur == 3)")
inc = '#include "config_page.h"\n'
decl = "    cfgui::State config_state;\n"
if start < 0 or end < start or g.count(inc) != 1 or g.count(decl) != 1:
    print("gcs.cpp is not the version I expected (is mavui01.py done?); nothing changed"); sys.exit(1)
shutil.copy(gp, gp + ".bak_setup01")
g = g[:start] + "        if (shell.cur == 2) setupui::setup_page(setup_state, link, s, ok, now);\n\n" + g[end:]
g = g.replace(inc, inc + '#include "setup_page.h"\n').replace(decl, decl + "    setupui::State setup_state;\n")
open(gp, "w").write(g)
print("patched gcs/gcs.cpp (old one saved as gcs.cpp.bak_setup01)")
