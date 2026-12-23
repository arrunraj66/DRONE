# lab01.py: piece L3, the parts lab. Adds the LAB tab to the VEHICLE page and lets the 3D drone follow the chosen arm, material and propeller.
# Run install_new_look.sh first. Checks every anchor; changes nothing if one is missing.
import os, shutil, sys
for f in ["libs/arm_lab.h", "viewer/lab_page.h", "tests/test_arm_lab.cpp", "viewer/drone_hd.h"]:
    if not os.path.exists(f): print("missing file " + f + " (run install_new_look.sh first?); nothing changed"); sys.exit(1)
V, D, CM, T = "viewer/flight_viewer.cpp", "viewer/drone_hd.h", "CMakeLists.txt", "viewer/subtabs.h"
if "lab_page.h" in open(V).read():
    print("already patched"); sys.exit(0)
E = {V: [], D: [], CM: [], T: []}
def add(path, old, new): E[path].append((old, new))

add(T, "tw = 128 * s, total", "tw = (n > 5 ? 104 : 128) * s, total")            # six tabs must not cover the page title

add(D, "struct Frame4 {", '''// What the arms and propellers look like (the LAB tab fills this; the numbers here are the usual look).
struct Look { int arm_shape = 0;  float arm_w = 0.023f, arm_h = 0.023f;  float r = 0.085f, g = 0.09f, b = 0.10f, rough = 0.32f, metal = 0.25f;  bool weave = true;  float prop_r = 0;  int blades = 2; };
inline Look& look() { static Look l;  return l; }

struct Frame4 {''')
add(D, "inline void blades(V hub, float R, float angle, bool ccw, float alpha) {", "inline void blades(V hub, float R, float angle, bool ccw, float alpha, int count = 2) {")
add(D, "    for (int k = 0; k < 2; ++k) {\n        const float a = angle + k * TAU / 2;", "    for (int k = 0; k < count; ++k) {\n        const float a = angle + k * TAU / count;")
add(D, "inline void solid(const Frame4& f) {\n    const float k = scale_of(f), R = nearest(f) * 0.40f;",
    "inline void solid(const Frame4& f) {\n    const Look& lk = look();\n    const float k = scale_of(f), R = lk.prop_r > 0 ? std::min(lk.prop_r, nearest(f) * 0.49f) : nearest(f) * 0.40f;")
add(D, "        mat(0.085f, 0.09f, 0.10f, 0.32f, 0.25f, CARBON);  tube(d * (0.045f * k) + V{0, 0, -0.006f * k}, m + V{0, 0, -0.006f * k}, 0.0115f * k, 0.0115f * k);   // arm tube",
    '''        mat(lk.r, lk.g, lk.b, lk.rough, lk.metal, lk.weave ? CARBON : PLAIN);          // the arm: round, square or a flat plate
        {   const V a0 = d * (0.045f * k) + V{0, 0, -0.006f * k}, a1 = m + V{0, 0, -0.006f * k};
            if (lk.arm_shape == 0) tube(a0, a1, lk.arm_w / 2, lk.arm_w / 2);
            else {
                const V u = side * (lk.arm_w / 2), h{0, 0, lk.arm_h / 2};
                const V c[4] = {u + h, u * -1.0f + h, u * -1.0f - h, u - h}, n[4] = {{0, 0, 1}, side * -1.0f, {0, 0, -1}, side};
                glBegin(GL_QUADS);
                for (int q = 0; q < 4; ++q) { nm(n[q]);  vx(a0 + c[q]);  vx(a1 + c[q]);  vx(a1 + c[(q + 1) % 4]);  vx(a0 + c[(q + 1) % 4]); }
                glEnd();
            } }''')
add(D, "blades(m + V{0, 0, 0.066f * k}, R, f.angle[i], f.ccw[i], 1.0f);", "blades(m + V{0, 0, 0.066f * k}, R, f.angle[i], f.ccw[i], 1.0f, lk.blades);")
add(D, "    const float k = scale_of(f), R = nearest(f) * 0.40f;\n    glEnable(GL_BLEND);", "    const float k = scale_of(f), R = look().prop_r > 0 ? std::min(look().prop_r, nearest(f) * 0.49f) : nearest(f) * 0.40f;\n    glEnable(GL_BLEND);")

add(V, '#include "build_page.h"', '#include "build_page.h"\n#include "lab_page.h"')
add(V, "int sub_vehicle = 0, sub_sensors = 0;", "gui::LabUi labui;                                       // the LAB tab (piece L3)\n    int sub_vehicle = 0, sub_sensors = 0;")
add(V, 'const char* const vtabs[5] = {"SELECT", "DESIGN", "BUILD", "LOOK", "NUMBERS"};', 'const char* const vtabs[6] = {"SELECT", "DESIGN", "BUILD", "LOOK", "NUMBERS", "LAB"};')
add(V, "gui::sub_tabs(vtabs, 5, sub_vehicle, DS.x);", "gui::sub_tabs(vtabs, 6, sub_vehicle, DS.x);\n                    if (sub_vehicle == 5) { gui::lab_panel(labui, bui);  gui::lab_look(labui, bui); }")

line = [l for l in open(CM).read().split("\n") if l.startswith("quad_test(test_scenery")]
if len(line) != 1: print("test_scenery line not found in CMakeLists.txt; nothing changed"); sys.exit(1)
add(CM, line[0], line[0] + "\nquad_test(test_arm_lab)                          # piece L3: arm formulas")

new = {}
for path, edits in E.items():
    s = open(path).read()
    for old, rep in edits:
        if s.count(old) != 1:
            print("anchor not found exactly once in " + path + ":\n  " + old.strip()[:80] + "\nnothing changed"); sys.exit(1)
        s = s.replace(old, rep)
    new[path] = s
for path, s in new.items():
    shutil.copy(path, path + ".bak_lab01"); open(path, "w").write(s)
print("patched " + ", ".join(sorted(new)))
