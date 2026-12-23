# play01.py: pieces L4 to L7. Gate course, motor failures, hills, replay, gamepad, rangefinder, lidar, onboard camera, scene list with undo.
# Run install_vibration.sh first. Checks every anchor; changes nothing if one is missing.
import os, shutil, sys
for f in ["sim/quadsim/ground.h", "sim/quadsim/rays.h", "libs/play_logic.h", "viewer/play.h", "tests/test_play.cpp", "sim/quadsim/vibration.h"]:
    if not os.path.exists(f): print("missing file " + f + " (run the earlier installers first?); nothing changed"); sys.exit(1)
QH, QC, HR, HS, V, CM = "sim/quadsim/quadsim.h", "sim/quadsim/quadsim.cpp", "viewer/hd_render.h", "viewer/hd_scene.h", "viewer/flight_viewer.cpp", "CMakeLists.txt"
if "ground.h" in open(QH).read():
    print("already patched"); sys.exit(0)
E = {QH: [], QC: [], HR: [], HS: [], V: [], CM: []}
def add(path, old, new): E[path].append((old, new))

add(QH, '#include "quat.h"\n', '#include "quat.h"\n#include <algorithm>\n#include "ground.h"\n')
add(QH, "    BatteryParams battery;                 // the pack (all zeros = no battery, nothing changes)\n",
"""    BatteryParams battery;                 // the pack (all zeros = no battery, nothing changes)
    std::array<double, 4> health{1, 1, 1, 1};  // how much of its push each motor still gives (1 = healthy, 0 = dead)
    const Ground* ground_shape = nullptr;      // hills (piece L6). Null = flat ground at height 0, as before
""")
add(QH, "    void set_mass(double kg) { if (kg > 0) p_.mass = kg; }", "    void set_health(int motor, double h) { p_.health[(size_t)motor] = std::max(0.0, std::min(1.0, h)); }\n    void set_ground(const Ground* g) { p_.ground_shape = g; }\n    void set_mass(double kg) { if (kg > 0) p_.mass = kg; }")
add(QC, "        force_body.z -= T;\n", "        T *= p.health[i];                                       // a damaged motor or propeller pushes less\n        force_body.z -= T;\n")
add(QC, "        torque.z +=  p.spin[i] * p.kQ * w2;", "        torque.z +=  p.spin[i] * p.kQ * w2 * p.health[i];")
add(QC, "            const double depth = s.pos.z + arm_world.z;", "            const double floor_h = p.ground_shape ? p.ground_shape->height(s.pos.x + arm_world.x, s.pos.y + arm_world.y) : 0.0;\n            const double depth = s.pos.z + arm_world.z + floor_h;")
add(QC, "        const double z = std::max(0.15 * radius, -s.pos.z);", "        const double z = std::max(0.15 * radius, -s.pos.z - (p.ground_shape ? p.ground_shape->height(s.pos.x, s.pos.y) : 0.0));")

add(HR, "int w, h;  float fov_deg = 60; };", "int w, h;  float fov_deg = 60;  int x = 0, y = 0;  bool reuse_shadows = false; };")
add(HS, '#include "scenery.h"\n', '#include "scenery.h"\n#include "ground.h"\n')
add(HS, "inline Light light_at(double hour, double fog) {", """// the hills to draw (null = flat)
inline const Ground*& hills() { static const Ground* g = nullptr;  return g; }

inline void hill_mesh(const Ground& g) {
    const float step = 6.0f, half = 396.0f;
    auto put = [&](float x, float z) {
        const double n = -z, e = x, d = 1.0;
        const float h = (float)g.height(n, e), dn = (float)(g.height(n + d, e) - g.height(n - d, e)) / 2, de = (float)(g.height(n, e + d) - g.height(n, e - d)) / 2;
        const float len = std::sqrt(de * de + 1 + dn * dn);
        glNormal3f(-de / len, 1 / len, dn / len);  glVertex3f(x, h - 0.01f, z);
    };
    for (float z = -half; z < half; z += step) {
        glBegin(GL_QUAD_STRIP);
        for (float x = -half; x <= half; x += step) { put(x, z);  put(x, z + step); }
        glEnd();
    }
}

inline Light light_at(double hour, double fog) {""")
add(HS, "    R.shadow_pass(0, L, p.x, p.y, p.z, std::max(2.5f, 6.0f * hdm::scale_of(f)), casters);\n    R.shadow_pass(1, L, p.x, 0, p.z, 70.0f, casters);\n    glViewport(0, 0, v.w, v.h);\n",
"""    if (!v.reuse_shadows) {
        R.shadow_pass(0, L, p.x, p.y, p.z, std::max(2.5f, 6.0f * hdm::scale_of(f)), casters);
        R.shadow_pass(1, L, p.x, 0, p.z, 70.0f, casters);
    }
    glViewport(v.x, v.y, v.w, v.h);
""")
add(HS, "    glBegin(GL_QUADS);  glNormal3f(0, 1, 0);  glVertex3f(-400, -0.01f, -400);  glVertex3f(400, -0.01f, -400);  glVertex3f(400, -0.01f, 400);  glVertex3f(-400, -0.01f, 400);  glEnd();\n",
"""    if (hills()) hill_mesh(*hills());
    else { glBegin(GL_QUADS);  glNormal3f(0, 1, 0);  glVertex3f(-400, -0.01f, -400);  glVertex3f(400, -0.01f, -400);  glVertex3f(400, -0.01f, 400);  glVertex3f(-400, -0.01f, 400);  glEnd(); }
""")

add(V, '#include "lab_page.h"\n', '#include "lab_page.h"\n#include "play.h"\n')
add(V, "    int sub_vehicle = 0, sub_sensors = 0;", "    gui::PlayUi play;                                       // gates, failures, hills, replay, sensors, scene list\n    play.load(world_path, arena_origin);\n    int sub_vehicle = 0, sub_sensors = 0;")
add(V, "        // Z and X still work, but only while nobody has asked the drone to fly itself (piece 38).\n", "        if (play.gamepad(roll_t, pitch_t, yaw_rate, STICK)) flight->fly_by_stick();\n        // Z and X still work, but only while nobody has asked the drone to fly itself (piece 38).\n")
add(V, "(held(GLFW_KEY_X) ? 0.04 : 0);   // Z more, X less", "(held(GLFW_KEY_X) ? 0.04 : 0) + play.pad_throttle;   // Z more, X less")
add(V, "        while (accumulator >= LOOP && !frozen) {\n", "        if (play.replaying) accumulator = 0;              // the flight waits while you watch\n        while (accumulator >= LOOP && !frozen && !play.replaying) {\n")
add(V, "            hal->tick();                            // the world moves one flight tick and makes a new IMU sample\n", "            play.before_tick(hal->sim());\n            hal->tick();                            // the world moves one flight tick and makes a new IMU sample\n")
add(V, "            flight->step(*hal);                     // the flight code reads it and writes the motors\n", "            flight->step(*hal);                     // the flight code reads it and writes the motors\n            play.after_tick(hal->sim().s, sim_time + LOOP);\n")
add(V, "const double foot_height = -hal->sim().s.pos.z - qp.leg_drop_m;", "const double foot_height = -hal->sim().s.pos.z - qp.leg_drop_m - play.height_at(hal->sim().s.pos.x, hal->sim().s.pos.y);")
add(V, "        const QuadState& s = hal->sim().s;\n        Euler te", "        const QuadState s = play.shown(hal->sim().s, dt);\n        play.sense(hal->sim().obstacles, s);\n        Euler te")
add(V, "            hd::scene(hv, world, wui.on, scenery,", "            play.before_scene();\n            hd::scene(hv, world, wui.on, scenery,")
add(V, "        wd::draw_props(props, pui.sel,", "        play.draw3d();\n        wd::draw_props(props, pui.sel,")
add(V, "        if (false) {                                // piece 37: the hand-drawn panels are gone, see the Sensors window\n",
"        if (hd_on) play.inset(w, h, world, wui.on, scenery, rig, (int)look_model, (int)look_theme, s, wui.time, wui.fog, (float)glfwGetTime());\n        if (false) {                                // piece 37: the hand-drawn panels are gone, see the Sensors window\n")
add(V, 'const char* const wtabs[3] = {"ENVIRONMENT", "OBJECTS", "EDITOR"};', 'const char* const wtabs[5] = {"ENVIRONMENT", "OBJECTS", "EDITOR", "PLAY", "EYES"};')
add(V, "gui::sub_tabs(wtabs, 3, sub_world, DS.x);", "gui::sub_tabs(wtabs, 5, sub_world, DS.x);\n                    if (sub_world == 3) play.play_panel(qp);\n                    if (sub_world == 4) play.eyes_panel();")
add(V, "                        gui::world_editor_panel(wed, world, world_path, wui.on, s.pos.x, s.pos.y);\n", "                        gui::world_editor_panel(wed, world, world_path, wui.on, s.pos.x, s.pos.y);\n                        play.scene_panel(wed, world);\n")

line = [l for l in open(CM).read().split("\n") if l.startswith("quad_test(test_vibration")]
if len(line) != 1: print("test_vibration line not found in CMakeLists.txt; nothing changed"); sys.exit(1)
add(CM, line[0], line[0] + "\nquad_test(test_play quadsim)                     # pieces L4 to L7")

new = {}
for path, edits in E.items():
    s = open(path).read()
    for old, rep in edits:
        if s.count(old) != 1:
            print("anchor not found exactly once in " + path + ":\n  " + old.strip()[:80] + "\nnothing changed"); sys.exit(1)
        s = s.replace(old, rep)
    new[path] = s
for path, s in new.items():
    shutil.copy(path, path + ".bak_play01"); open(path, "w").write(s)
print("patched " + ", ".join(sorted(new)))
