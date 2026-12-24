# tools/batch1.py: connects the flight patterns and the pause / step / speed bar. Checks everything first.
import shutil, sys
M, P, V, C, T = "vehicle/quad/mission.h", "gcs/plan_page.h", "viewer/flight_viewer.cpp", "CMakeLists.txt", "tests/test_plan.cpp"
text = {p: open(p, encoding="utf-8").read() for p in (M, P, V, C, T)}
if "test_patterns" in text[C]:
    sys.exit("already patched")
def swap(p, old, new):
    if text[p].count(old) != 1:
        sys.exit("STOP, nothing changed: did not find exactly once in %s: %s" % (p, old[:60]))
    text[p] = text[p].replace(old, new)

swap(M, "constexpr int MISSION_MAX = 50; ", "constexpr int MISSION_MAX = 200;")     # surveys need more points
swap(T, "i < 51; ++i) big.pts", "i < MISSION_MAX + 1; ++i) big.pts")
swap(P, '#include "airspace_layer.h"\n', '#include "airspace_layer.h"\n#include "pattern_panel.h"\n')
swap(P, "    plan::Plan plan;\n", "    plan::Plan plan;\n    patui::State pat;                      // flight patterns and the drawn shape\n")
swap(P, "    tileui::toolbar(st.tiles);\n",
        '    ImGui::RadioButton("a shape corner", &st.tool, 2);  ImGui::SameLine();\n'
        '    if (ImGui::Button("patterns...")) { st.pat.open = !st.pat.open;  st.tool = st.pat.open ? 2 : 0; }\n'
        "    tileui::toolbar(st.tiles);\n")
swap(P, "} else { pf.poly_n.push_back(mn);  pf.poly_e.push_back(me); }",
        "} else if (st.tool == 1) { pf.poly_n.push_back(mn);  pf.poly_e.push_back(me); }\n"
        "                else { st.pat.sn.push_back(mn);  st.pat.se.push_back(me); }")
swap(P, "else { const int i = nearest_corner(pf, mn, me, reach);",
        "else if (st.tool == 2) patui::remove_near(st.pat, mn, me, reach);\n            else { const int i = nearest_corner(pf, mn, me, reach);")
swap(P, "        const double zx = 0, zy = 0;\n", "        patui::draw(st.pat);\n        const double zx = 0, zy = 0;\n")
swap(P, "ImPlot::PlotText(t, q.e, q.n, ImVec2(10, -10));",
        "if (st.plan.pts.size() <= 40 || sel || i % 10 == 9) ImPlot::PlotText(t, q.e, q.n, ImVec2(10, -10));")
swap(P, "    drone_panel(st, link, s, ok, issues);\n", "    drone_panel(st, link, s, ok, issues);\n    patui::panel(st.pat, st.plan, st.sel, st.fit);\n")

swap(V, '#include "hitl_page.h"\n', '#include "hitl_page.h"\n#include "sim_bar.h"\n')
swap(V, "    bool z_wait = false;", "    gui::SimBar simbar;                              // pause, step, speed, reset\n    bool z_wait = false;")
swap(V, "        double speed = held(GLFW_KEY_M) ? 0.2 : 1.0;\n        accumulator += std::min(dt, 0.05) * speed;\n",
        "        accumulator += simbar.clock.take(dt, held(GLFW_KEY_M));\n")
swap(V, 'speed < 1 ? " [SLOW MOTION]" : ""', 'simbar.clock.paused ? " [PAUSED]" : (held(GLFW_KEY_M) || simbar.clock.speed < 0.95f) ? " [SLOW MOTION]" : ""')
swap(V, "        gui::frame_end();\n", "        if (simbar.draw()) restart();\n        gui::frame_end();\n")

text[C] += "\nquad_test(test_patterns)    # flight patterns and the simulation clock\n"
for p, t in text.items():
    shutil.copy(p, p + ".bak_batch1")
    open(p, "w", encoding="utf-8").write(t)
    print("patched", p)
