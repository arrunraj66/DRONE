# look01.py: pieces L1 and L2. Hooks the realistic renderer, the detailed Cube drone and the OpenStreetMap scenery into the viewer.
# Checks every anchor first; changes nothing if one is missing. Put the new files in place BEFORE running this.
import os, shutil, sys
need = ["viewer/drone_hd.h", "viewer/hd_render.h", "viewer/hd_scene.h", "viewer/scenery.h", "libs/scenery.h", "tests/test_scenery.cpp"]
for f in need:
    if not os.path.exists(f): print("missing file " + f + "; nothing changed"); sys.exit(1)
V = "viewer/flight_viewer.cpp"
if "hd_scene.h" in open(V).read():
    print("already patched"); sys.exit(0)
E = {}
def add(path, old, new, count=1): E.setdefault(path, []).append((old, new, count))

add("sim/quadsim/obstacles.h", "    Vec3 vel{0, 0, 0};                         // how fast the block itself moves (a rover, a moving wall), world NED m/s; 0 = standing still\n",
    "    Vec3 vel{0, 0, 0};                         // how fast the block itself moves (a rover, a moving wall), world NED m/s; 0 = standing still\n    bool hidden = false;                       // solid, but drawn and saved by someone else (the OpenStreetMap scenery)\n")
add("sim/quadsim/obstacles.h", "    bool tree = false;                         // only for the pictures: true draws a crown on top\n",
    "    bool tree = false;                         // only for the pictures: true draws a crown on top\n    bool hidden = false;                       // solid, but drawn and saved by someone else (the OpenStreetMap scenery)\n")
W = "sim/quadsim/world_edit.h"
add(W, "        if (std::hypot(n - c.n, e - c.e) <= c.r + slack)", "        if (!c.hidden && std::hypot(n - c.n, e - c.e) <= c.r + slack)")
add(W, "        if (n >= b.n0 - slack &&", "        if (!b.hidden && n >= b.n0 - slack &&")
add(W, 'for (const Box& x : w.solid.boxes) put(', 'for (const Box& x : w.solid.boxes) if (!x.hidden) put(')
add(W, "    for (const Cyl& c : w.solid.cyls) {\n        s += c.tree", "    for (const Cyl& c : w.solid.cyls) {\n        if (c.hidden) continue;\n        s += c.tree")
P = "viewer/world_page.h"
add(P, "i < w.solid.boxes.size(); ++i) { set(WKind::Building, a);", "i < w.solid.boxes.size(); ++i) if (!w.solid.boxes[i].hidden) { set(WKind::Building, a);")
add(P, "i < w.solid.cyls.size(); ++i) { set(WKind::Pillar, a);", "i < w.solid.cyls.size(); ++i) if (!w.solid.cyls[i].hidden) { set(WKind::Pillar, a);")
add(P, "try { w = World::load(path);", "try { World f = World::load(path);  for (const Box& b : w.solid.boxes) if (b.hidden) f.solid.boxes.push_back(b);\n            for (const Cyl& c : w.solid.cyls) if (c.hidden) f.solid.cyls.push_back(c);\n            w = f;")
add(P, "w.solid.boxes.size(), w.solid.cyls.size(), w.solid.zones.size(),", "(size_t)std::count_if(w.solid.boxes.begin(), w.solid.boxes.end(), [](const Box& b) { return !b.hidden; }),\n                        (size_t)std::count_if(w.solid.cyls.begin(), w.solid.cyls.end(), [](const Cyl& c) { return !c.hidden; }), w.solid.zones.size(),")
add("viewer/drone_model.h", "HEAVY, X500, VISION, N_MODELS };", "HEAVY, X500, VISION, CUBE_HD, N_MODELS };")
add("viewer/drone_model.h", '"PX4 VISION (NEON)"};', '"PX4 VISION (NEON)", "CUBE QUAD (HD)"};')
D = "viewer/drone_draw.h"
add(D, '#include "drone_model.h"\n', '#include "drone_model.h"\n#include "drone_hd.h"\n')
add(D, "// The one call the viewers use.\n", '''// The detailed Cube quad (drone_hd.h). In the realistic view hd_scene.h lights it; here it uses the simple built-in light.
inline hdm::Frame4 frame_of(const dm::Rig& G) {
    hdm::Frame4 f;
    for (int i = 0; i < 4; ++i) { f.mx[i] = (float)G.mx[i];  f.my[i] = (float)-G.my[i];  f.ccw[i] = G.spin[i] > 0;  f.angle[i] = (float)G.angle[i];  f.speed[i] = (float)std::fabs(G.w[i]); }
    return f;
}
inline void draw_cube(const dm::Rig& G, Vec3 pos_ned, Quat q) {
    const hdm::Frame4 f = frame_of(G);
    GLdouble M[16];  model_matrix(pos_ned, q, 1.0, hdm::leg_depth(f), M);
    const float sun[4] = {0.45f, 1.0f, 0.55f, 0.0f}, amb[4] = {0.45f, 0.45f, 0.5f, 1}, dif[4] = {0.9f, 0.88f, 0.82f, 1};
    glEnable(GL_LIGHTING);  glEnable(GL_LIGHT0);  glEnable(GL_COLOR_MATERIAL);  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);  glEnable(GL_NORMALIZE);
    glLightfv(GL_LIGHT0, GL_POSITION, sun);  glLightfv(GL_LIGHT0, GL_AMBIENT, amb);  glLightfv(GL_LIGHT0, GL_DIFFUSE, dif);
    glPushMatrix();  glMultMatrixd(M);  hdm::solid(f);
    glDisable(GL_LIGHTING);  glDisable(GL_COLOR_MATERIAL);
    hdm::props_blur(f);  glPopMatrix();
}

// The one call the viewers use.
''')
add(D, "inline void draw_any(int model, int theme, const dm::Rig& G, Vec3 pos_ned, Quat q) {\n", "inline void draw_any(int model, int theme, const dm::Rig& G, Vec3 pos_ned, Quat q) {\n    if (model == dm::CUBE_HD) { draw_cube(G, pos_ned, q);  return; }\n")
add(V, '#include "world_draw.h"', '#include "hd_scene.h"\n#include "world_draw.h"')
add(V, "double look_model = dm::VISION, look_theme = 0;", "double look_model = dm::CUBE_HD, look_theme = 0;")
add(V, "bool show_hud = true, neon_scene = true;", "bool show_hud = true, neon_scene = false;")
add(V, "    gui::WorldUi wui;  wui.time", '''    // Real streets and buildings, if tools/fetch_osm.py has made scenery.txt next to world.cfg. Solid for the drone, never saved into world.cfg.
    const Scenery scenery = Scenery::load(world_path.substr(0, world_path.size() - 9) + "scenery.txt");
    if (!scenery.error.empty()) std::fprintf(stderr, "%s\\n", scenery.error.c_str());
    if (!scenery.empty()) {
        const int boxes = add_solids(scenery, world);
        std::printf("scenery: %zu buildings (%d solid boxes), %zu roads, %zu trees. Map data (c) OpenStreetMap contributors\\n", scenery.houses.size(), boxes, scenery.roads.size(), scenery.trees.size());
    }
    gui::WorldUi wui;  wui.time''')
add(V, "if (neon_on) { neon::grid(cam.x, cam.z);", '''const bool hd_on = !neon_on && (int)look_model != dm::WIRE && hd::renderer().init();     // the realistic view (F3 switches to neon)
        if (hd_on) {
            const hd::View hv{cam.x, cam.y, cam.z, cam.yaw, cam.pitch, w, h};
            hd::scene(hv, world, wui.on, scenery, rig, (int)look_model, (int)look_theme, s.pos, s.q, wui.time, wui.fog, (float)glfwGetTime());
        }
        else if (neon_on) { neon::grid(cam.x, cam.z);''')
add(V, "wd::draw_world(world, style_neon, glfwGetTime());", "if (!hd_on) wd::draw_world(world, style_neon, glfwGetTime());")
add(V, "dd::draw_any((int)look_model, (int)look_theme, rig, s.pos, s.q);", "if (!hd_on) dd::draw_any((int)look_model, (int)look_theme, rig, s.pos, s.q);")
add("viewer/world_panel.h", 'ImGui::RadioButton("Daylight", &style, 1);', 'ImGui::RadioButton("Realistic", &style, 1);')
CM = "CMakeLists.txt"
line = [l for l in open(CM).read().split("\n") if l.startswith("quad_test(test_world_edit")]
if len(line) != 1: print("test_world_edit line not found in CMakeLists.txt; nothing changed"); sys.exit(1)
add(CM, line[0], line[0] + "\nquad_test(test_scenery quadsim)                 # piece L2: OpenStreetMap scenery")

new = {}
for path, edits in E.items():
    s = open(path).read()
    for old, rep, count in edits:
        if s.count(old) != count:
            print("anchor not found exactly once in " + path + ":\n  " + old.strip()[:80] + "\nnothing changed"); sys.exit(1)
        s = s.replace(old, rep)
    new[path] = s
for path, s in new.items():
    shutil.copy(path, path + ".bak_look01"); open(path, "w").write(s)
print("patched %d files: %s" % (len(new), ", ".join(sorted(new))))
