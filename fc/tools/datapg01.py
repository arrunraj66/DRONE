# datapg01.py: piece M2. (1) gcs/instruments.h: the History gets ground speed, battery volts and amps. (2) gcs/gcs.cpp: the DATA page now lives in
# gcs/data_page.h. Checks first; changes nothing if any anchor is missing or appears twice. Put gcs/data_page.h in place BEFORE running this.
import os, shutil, sys
ip, gp = "gcs/instruments.h", "gcs/gcs.cpp"
if not os.path.exists("gcs/data_page.h"):
    print("gcs/data_page.h is missing: create it first"); sys.exit(1)
i = open(ip).read(); g = open(gp).read()
if "dataui::data_page" in g:
    print("already patched"); sys.exit(0)
i_edits = [
 ("    std::vector<float> t, roll, pitch, alt, climb, pn, pe;\n", "    std::vector<float> t, roll, pitch, alt, climb, pn, pe, speed, volts, amps;\n"),
 ("climb.push_back(-s.vd);  pn.push_back((float)n);  pe.push_back((float)e);\n",
  "climb.push_back(-s.vd);  pn.push_back((float)n);  pe.push_back((float)e);\n"
  "        speed.push_back(std::sqrt(s.vn * s.vn + s.ve * s.ve));  volts.push_back(s.volts);  amps.push_back(s.amps);\n"),
]
old_while = "        while (t.size() > 1 && now - t.front() > 60) { t.erase(t.begin());  roll.erase(roll.begin());  pitch.erase(pitch.begin());  alt.erase(alt.begin());  climb.erase(climb.begin());  pn.erase(pn.begin());  pe.erase(pe.begin()); }\n"
new_while = ("        while (t.size() > 1 && now - t.front() > 60) for (std::vector<float>* v : {&t, &roll, &pitch, &alt, &climb, &pn, &pe, &speed, &volts, &amps}) v->erase(v->begin());\n")
i_edits.append((old_while, new_while))
for a, b in i_edits:
    if i.count(a) != 1:
        print("instruments.h is not what I expected (anchor not found exactly once):\n  " + a.strip()[:70] + "\nnothing changed"); sys.exit(1)
start = g.find("        if (shell.cur == 0) {\n        // ---------------- DATA:")
end = g.find("        if (shell.cur == 1) planui::plan_page(")
decl = "    float takeoff_h = 5.0f;  bool force = false;  float goto_n = 20.0f, goto_e = 0.0f;\n"
inc = '#include "instruments.h"\n'
if start < 0 or end < start or g.count(decl) != 1 or g.count(inc) != 1 or g.count("if (shell.cur == 0) {") != 1:
    print("gcs.cpp is not the version I expected; nothing changed"); sys.exit(1)
shutil.copy(ip, ip + ".bak_datapg01"); shutil.copy(gp, gp + ".bak_datapg01")
for a, b in i_edits: i = i.replace(a, b)
g = g[:start] + "        if (shell.cur == 0) dataui::data_page(data_state, link, s, hist, ok, now);\n\n" + g[end:]
g = g.replace(decl, "    dataui::State data_state;\n").replace(inc, inc + '#include "data_page.h"\n')
open(ip, "w").write(i); open(gp, "w").write(g)
print("patched gcs/instruments.h and gcs/gcs.cpp (old ones saved as .bak_datapg01)")
