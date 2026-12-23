# planui01.py: puts the new PLAN page (gcs/plan_page.h, piece M4) into gcs/gcs.cpp. Checks first; changes nothing if anything is not as expected.
import shutil, sys
p = "gcs/gcs.cpp"
s = open(p).read()
if "plan_page.h" in s:
    print("already patched"); sys.exit(0)
a1 = '#include "instruments.h"\n'
a2 = '    std::vector<PlanPoint> plan;  bool land_end = false;  float plan_h = 6.0f;  long seen_download = 0;\n'
b0 = '        if (shell.cur == 1) {\n        // ---------------- PLAN: the map (north up) and the list of waypoints ----------------\n'
b1 = '        if (shell.cur == 2) {\n'
w0 = '    GLFWwindow* win = glfwCreateWindow(1600, 900, "drone ground station", nullptr, nullptr);\n'
if s.count(a1) != 1 or s.count(a2) != 1 or s.count(b0) != 1 or s.count(b1) != 1 or s.count(w0) != 1 or s.index(b0) > s.index(b1):
    print("gcs.cpp is not the M1 version I expected (anchors not found exactly once); nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_planui01")
i, j = s.index(b0), s.index(b1)
s = s[:i] + "        if (shell.cur == 1) planui::plan_page(plan_state, link, s, hist, ok);\n\n" + s[j:]
s = s.replace(a2, "    planui::State plan_state;\n")
s = s.replace(a1, a1 + '#include "plan_page.h"\n')
# a window that fits the screen (it was always 1600 x 900)
s = s.replace(w0, '    int win_w = 1600, win_h = 900;\n'
                  '    if (const GLFWvidmode* vm = glfwGetVideoMode(glfwGetPrimaryMonitor())) { win_w = std::min(win_w, vm->width - 60);  win_h = std::min(win_h, vm->height - 100); }\n'
                  '    GLFWwindow* win = glfwCreateWindow(win_w, win_h, "drone ground station", nullptr, nullptr);\n')
open(p, "w").write(s)
print("patched gcs/gcs.cpp (old one saved as gcs/gcs.cpp.bak_planui01)")
