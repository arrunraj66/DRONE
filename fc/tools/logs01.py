# logs01.py: piece M8. Adds the LOGS page: gcs/gcs_shell.h gets a sixth page (rail item, name, blurb, icon) and the SETUP blurb loses "(later)";
# gcs/gcs.cpp includes gcs/logs_page.h, keeps a logsui::State, records in the background and draws the page. Checks first; changes nothing
# if an anchor is missing. Put libs/tlog.h and gcs/logs_page.h in place, and run tools/setup01.py, BEFORE this.
import os, shutil, sys
sp, gp = "gcs/gcs_shell.h", "gcs/gcs.cpp"
for f in ("libs/tlog.h", "gcs/logs_page.h"):
    if not os.path.exists(f):
        print(f + " is missing: create it first"); sys.exit(1)
s = open(sp).read(); g = open(gp).read()
if "logsui::logs_page" in g or '"LOGS"' in s:
    print("already patched"); sys.exit(0)
es = [
 ("constexpr int N_PAGES = 5;                      // 0 DATA, 1 PLAN, 2 SETUP, 3 CONFIG, 4 LINK",
  "constexpr int N_PAGES = 6;                      // 0 DATA, 1 PLAN, 2 SETUP, 3 CONFIG, 4 LINK, 5 LOGS"),
 ('{"DATA", "PLAN", "SETUP", "CONFIG", "LINK"}', '{"DATA", "PLAN", "SETUP", "CONFIG", "LINK", "LOGS"}'),
 ('"calibration and modes (later)", "the parameters of the drone", "how this program talks to the drone"}',
  '"checklist, failsafes, sit-still test", "the parameters of the drone", "how this program talks to the drone", "record and look at flights"}'),
 ("    default:                                                                     // LINK: two boxes joined\n",
  "    case 4:                                                                      // LINK: two boxes joined\n"),
 ("        dl->AddLine(ImVec2(c.x - r * 0.3f, c.y), ImVec2(c.x + r * 0.3f, c.y), k, t);\n        break;\n    }\n",
  "        dl->AddLine(ImVec2(c.x - r * 0.3f, c.y), ImVec2(c.x + r * 0.3f, c.y), k, t);\n        break;\n"
  "    default:                                                                     // LOGS: a page with lines of text\n"
  "        dl->AddRect(ImVec2(c.x - r * 0.8f, c.y - r), ImVec2(c.x + r * 0.8f, c.y + r), k, 0, 0, t);\n"
  "        for (int i = 0; i < 3; ++i) dl->AddLine(ImVec2(c.x - r * 0.45f, c.y - r * 0.5f + i * r * 0.5f), ImVec2(c.x + r * 0.45f, c.y - r * 0.5f + i * r * 0.5f), k, t);\n"
  "        break;\n    }\n"),
]
eg = [
 ('#include "mavlink_page.h"\n', '#include "mavlink_page.h"\n#include "logs_page.h"\n'),
 ("    mavui::State mav_state;\n", "    mavui::State mav_state;\n    logsui::State logs_state;\n"),
 ("        if (shell.cur == 4) mavui::link_page(mav_state, link, s, ok, conn, now_us);\n",
  "        if (shell.cur == 4) mavui::link_page(mav_state, link, s, ok, conn, now_us);\n"
  "        logsui::tick(logs_state, s, ok, now);                                   // recording goes on whatever page is showing\n"
  "        if (shell.cur == 5) logsui::logs_page(logs_state, s, ok, now);\n"),
]
for txt, edits in ((s, es), (g, eg)):
    for a, b in edits:
        if txt.count(a) != 1:
            print("anchor not found exactly once:\n  " + a.strip()[:70] + "\n(are setup01.py and mavui01.py done?) nothing changed"); sys.exit(1)
shutil.copy(sp, sp + ".bak_logs01"); shutil.copy(gp, gp + ".bak_logs01")
for a, b in es: s = s.replace(a, b)
for a, b in eg: g = g.replace(a, b)
open(sp, "w").write(s); open(gp, "w").write(g)
print("patched gcs/gcs_shell.h and gcs/gcs.cpp")
