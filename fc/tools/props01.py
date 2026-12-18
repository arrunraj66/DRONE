#!/usr/bin/env python3
# Movable objects (piece 49): the edits to existing files. The new files (props.h, test_props.cpp, props_draw.h, props_panel.h) come as heredocs.
# Safe: nothing is written to a file unless every anchor is found exactly once. A file that already has the change is skipped.
# Backups are kept as <name>.bak_props01.
import shutil, sys

bad = 0
def backup(path): shutil.copy(path, path + ".bak_props01")

def patch(path, edits, done_mark):
    global bad
    s = open(path).read()
    if done_mark in s:
        print(path, ": already applied, skipped"); return
    for old, new in edits:
        n = s.count(old)
        if n != 1:
            print(path, ": expected 1 match, found", n, "for:", old[:70].replace("\n", " ")); bad += 1; return
    for old, new in edits: s = s.replace(old, new)
    backup(path); open(path, "w").write(s)
    print(path, ": patched (", len(edits), "changes )")

def tolerant(path, steps, done_mark):
    """steps: (what, needle, mode, text): put text as new lines before / after the ONE line containing needle; mode 'token' replaces inside that line."""
    global bad
    s = open(path).read()
    if done_mark in s:
        print(path, ": already applied, skipped"); return
    lines = s.splitlines(True)
    todo = []
    for what, needle, mode, text in steps:
        hits = [i for i, l in enumerate(lines) if needle in l]
        if len(hits) != 1:
            print(path, ": cannot place '%s': the line containing   %s   was found %d times (need 1). Nothing was changed in this file." % (what, needle, len(hits))); bad += 1; return
        todo.append((hits[0], mode, text))
    for i, mode, text in sorted(todo, key=lambda t: -t[0]):      # bottom up, so the line numbers stay right
        if mode == "before": lines.insert(i, text)
        elif mode == "after": lines.insert(i + 1, text)
        else: lines[i] = lines[i].replace(text[0], text[1], 1)
    backup(path); open(path, "w").write("".join(lines))
    print(path, ": patched (", len(steps), "changes )")

patch('sim/quadsim/obstacles.h', [
 (r'''    double h;                                  // height of the roof above the ground, m
};
''',
  r'''    double h;                                  // height of the roof above the ground, m
    Vec3 vel{0, 0, 0};                         // how fast the block itself moves (a rover, a moving wall), world NED m/s; 0 = standing still
};
'''),
 (r'''    bool tree = false;                         // only for the pictures: true draws a crown on top
};
''',
  r'''    bool tree = false;                         // only for the pictures: true draws a crown on top
    Vec3 vel{0, 0, 0};                         // how fast it moves, world NED m/s; 0 = standing still
};
'''),
 (r'''    // The ball is treated as a point and every solid is grown by r. The way out is the nearest face (a side or the roof).
    bool probe(Vec3 p, double r, double* depth, Vec3* normal) const {
        const double ht = -p.z;
        double best = 0;  Vec3 bn{0, 0, 0};  bool hit = false;
        auto consider = [&](double d, Vec3 n) { if (d > best) { best = d;  bn = n;  hit = true; } };
        for (const Box& b : boxes) {
''',
  r'''    // The ball is treated as a point and every solid is grown by r. The way out is the nearest face (a side or the roof).
    // If surf_vel is given, it receives the velocity of the solid that was hit (so a moving roof can carry the drone and a moving wall can push it).
    bool probe(Vec3 p, double r, double* depth, Vec3* normal, Vec3* surf_vel = nullptr) const {
        const double ht = -p.z;
        double best = 0;  Vec3 bn{0, 0, 0}, bv{0, 0, 0};  bool hit = false;
        auto consider = [&](double d, Vec3 n, const Vec3& v) { if (d > best) { best = d;  bn = n;  bv = v;  hit = true; } };
        for (const Box& b : boxes) {
'''),
 (r'''            int k = 0;  for (int i = 1; i < 5; ++i) if (d[i] < d[k]) k = i;
            consider(d[k], n[k]);
        }
''',
  r'''            int k = 0;  for (int i = 1; i < 5; ++i) if (d[i] < d[k]) k = i;
            consider(d[k], n[k], b.vel);
        }
'''),
 (r'''            const double side = c.r + r - dist, top = (c.h + r) - ht;
            if (side < top) consider(side, dist > 1e-9 ? Vec3{dn / dist, de / dist, 0} : Vec3{1, 0, 0});
            else consider(top, Vec3{0, 0, -1});
        }
        if (hit) { *depth = best;  *normal = bn; }
        return hit;
''',
  r'''            const double side = c.r + r - dist, top = (c.h + r) - ht;
            if (side < top) consider(side, dist > 1e-9 ? Vec3{dn / dist, de / dist, 0} : Vec3{1, 0, 0}, c.vel);
            else consider(top, Vec3{0, 0, -1}, c.vel);
        }
        if (hit) { *depth = best;  *normal = bn;  if (surf_vel) *surf_vel = bv; }
        return hit;
'''),
], done_mark='// If surf_vel is given, it receives the velocity of the solid that was hit (so a moving roof can carry the drone and a moving wall can push it).')

patch('sim/quadsim/quadsim.cpp', [
 (r'''        const Vec3 pw = s.pos + rotate(s.q, body);
        double depth = 0;  Vec3 n{0, 0, 0};
        if (!o.probe(pw, r, &depth, &n)) return;
        const Vec3 vp = s.vel + rotate(s.q, cross(s.omega, body));       // how fast this point moves, world axes
        const double vn = dot(vp, n);                                    // negative: moving into the surface
''',
  r'''        const Vec3 pw = s.pos + rotate(s.q, body);
        double depth = 0;  Vec3 n{0, 0, 0}, sv{0, 0, 0};
        if (!o.probe(pw, r, &depth, &n, &sv)) return;
        const Vec3 vp = s.vel + rotate(s.q, cross(s.omega, body)) - sv;  // how fast this point moves, world axes, seen from the solid (a moving roof carries it, a moving wall pushes it)
        const double vn = dot(vp, n);                                    // negative: moving into the surface
'''),
], done_mark='const Vec3 vp = s.vel + rotate(s.q, cross(s.omega, body)) - sv;  // how fast this point moves, world axes, seen from the solid (a moving roof carries it, a moving wall pushes it)')

tolerant("CMakeLists.txt", [
    ("test_props", "quad_test(test_world quadsim)", "after", "quad_test(test_props quadsim)\n"),
], done_mark="quad_test(test_props")

tolerant("viewer/flight_viewer.cpp", [
 ('includes', '#include "world_panel.h"', 'after', '#include "props_draw.h"\n#include "props_panel.h"\n'),
 ('state', 'bool was_hit = false;', 'after', '    // Movable objects (piece 49): cubes, cylinders, poles, pads, a rover you drive. Saved in props.cfg next to vehicle.cfg.\n    std::vector<Prop> props;\n    gui::PropsUi pui;\n    std::string props_path;\n    {   std::string pp = argc > 1 ? argv[1] : CFG_PATH;\n        const size_t sl = pp.find_last_of(\'/\');\n        props_path = (sl == std::string::npos ? std::string() : pp.substr(0, sl + 1)) + "props.cfg";\n        try { if (props_load(props_path, &props)) std::printf("props: %s (%zu objects)\\n", props_path.c_str(), props.size()); }\n        catch (const std::exception& e) { std::fprintf(stderr, "%s\\nstarting with no props\\n", e.what()); }\n    }\n'),
 ('update', 'piece 37: replaced by the Sensors window', 'before', "        {   // movable objects (piece 49): move them, hand the solid ones to the simulator (with their speed), read the rover's controls\n            static double last_sim_time = 0;\n            const double pdt = std::max(0.0, std::min(0.1, sim_time - last_sim_time));  last_sim_time = sim_time;      // sim time, so a pause or a restart does not make them jump\n            const bool kb = !ImGui::GetIO().WantTextInput;\n            double drive = pui.drive, turn = pui.turn;\n            if (kb) {\n                if (glfwGetKey(win, GLFW_KEY_KP_8) == GLFW_PRESS) drive += 1;\n                if (glfwGetKey(win, GLFW_KEY_KP_5) == GLFW_PRESS) drive -= 1;\n                if (glfwGetKey(win, GLFW_KEY_KP_6) == GLFW_PRESS) turn += 1;\n                if (glfwGetKey(win, GLFW_KEY_KP_4) == GLFW_PRESS) turn -= 1;\n            }\n            for (Prop& p : props) p.update(pdt, drive, turn);\n            Obstacles merged = wui.on ? world.solid : Obstacles{};\n            props_to_obstacles(props, merged);\n            hal->sim().obstacles = merged;\n        }\n"),
 ('draw', 'wd::rain(world', 'before', '        wd::draw_props(props, pui.sel, neon_on || (int)look_model == dm::WIRE, glfwGetTime(), world);       // movable objects (piece 49)\n'),
 ('panel', 'gui::world_panel(wui, neon_scene', 'after', '        gui::props_panel(props, pui, s.pos, props_path);\n'),
], done_mark="wd::draw_props")

if bad:
    print("\nSome edits could not be placed (see above).")
    sys.exit(1)
print("\nprops01: done")
