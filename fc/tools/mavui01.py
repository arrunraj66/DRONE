# mavui01.py: piece M6. gcs/gcs.cpp: the LINK page now lives in gcs/mavlink_page.h (with the message inspector). Checks first; changes nothing
# if an anchor is missing. Put link/mav_inspect.h and gcs/mavlink_page.h in place, and run tools/inspect01.py, BEFORE this.
import os, shutil, sys
gp = "gcs/gcs.cpp"
for f in ("link/mav_inspect.h", "gcs/mavlink_page.h"):
    if not os.path.exists(f):
        print(f + " is missing: create it first"); sys.exit(1)
g = open(gp).read()
if "mavui::link_page" in g:
    print("already patched"); sys.exit(0)
start = g.find("        if (shell.cur == 4) {\n        // ---------------- LINK:")
end = g.find("        gui::frame_end();")
inc = '#include "config_page.h"\n'
decl = "    cfgui::State config_state;\n"
if start < 0 or end < start or g.count(inc) != 1 or g.count(decl) != 1:
    print("gcs.cpp is not the version I expected (are datapg01.py and cfgpg01.py done?); nothing changed"); sys.exit(1)
shutil.copy(gp, gp + ".bak_mavui01")
g = g[:start] + "        if (shell.cur == 4) mavui::link_page(mav_state, link, s, ok, conn, now_us);\n\n" + g[end:]
# mav_inspect.h must come before any other MAVLink header in this file: put it first among the includes
first = g.find("#include")
g = g[:first] + '#include "mav_inspect.h"\n' + g[first:]
g = g.replace(inc, inc + '#include "mavlink_page.h"\n').replace(decl, decl + "    mavui::State mav_state;\n")
open(gp, "w").write(g)
print("patched gcs/gcs.cpp (old one saved as gcs.cpp.bak_mavui01)")
