#!/usr/bin/env python3
# GUI upgrade (futuristic look): the small edits to six existing files. The big and new files come as heredocs in the same message.
# Safe: a file is changed only if every old text is found exactly once; a file that already has the change is skipped.
# Backups are kept next to each file as <name>.bak_gui01.
import sys, shutil
def patch(path, edits, done_mark=None, done_absent=None):
    s = open(path).read()
    if (done_mark is not None and done_mark in s) or (done_absent is not None and done_absent not in s):
        print(path, ": already applied, skipped"); return
    for old, new in edits:
        n = s.count(old)
        if n != 1:
            print(path, ": expected 1 match, found", n, "for:", old[:70].replace("\n", " ")); sys.exit(1)
    for old, new in edits: s = s.replace(old, new)
    shutil.copy(path, path + ".bak_gui01")
    open(path, "w").write(s)
    print(path, ": patched (", len(edits), "changes, backup", path + ".bak_gui01)")

patch('viewer/plots.h', [
 (r'''    c[ImPlotCol_FrameBg]    = ImVec4(0, 0, 0, 0);                  // the panel behind it already has a colour
    c[ImPlotCol_PlotBg]     = ImVec4(0.06f, 0.07f, 0.09f, 1.00f);
    c[ImPlotCol_PlotBorder] = ImVec4(0.17f, 0.19f, 0.23f, 1.00f);
    c[ImPlotCol_AxisGrid]   = ImVec4(0.22f, 0.24f, 0.29f, 1.00f);
    c[ImPlotCol_LegendBg]   = ImVec4(0.09f, 0.10f, 0.12f, 0.85f);
}
''',
  r'''    c[ImPlotCol_FrameBg]    = ImVec4(0, 0, 0, 0);                  // the panel behind it already has a colour
    c[ImPlotCol_PlotBg]     = ImVec4(0.00f, 0.03f, 0.05f, 0.85f);
    c[ImPlotCol_PlotBorder] = ImVec4(0.25f, 0.95f, 1.00f, 0.35f);
    c[ImPlotCol_AxisGrid]   = ImVec4(0.25f, 0.95f, 1.00f, 0.14f);
    c[ImPlotCol_AxisText]   = ImVec4(0.55f, 0.80f, 0.85f, 1.00f);
    c[ImPlotCol_LegendBg]   = ImVec4(0.02f, 0.08f, 0.11f, 0.85f);
    c[ImPlotCol_LegendBorder] = ImVec4(0.25f, 0.95f, 1.00f, 0.30f);
}
'''),
], done_mark='c[ImPlotCol_LegendBorder] = ImVec4(0.25f, 0.95f, 1.00f, 0.30f);')

patch('viewer/menu.h', [
 (r'''        const float height = LINE * (4 + (float)mine.size()) + 8;
        glColor3f(0.05f, 0.05f, 0.08f);  glBegin(GL_QUADS);
        glVertex2f(X0, TOP);  glVertex2f(X0 + WIDTH, TOP);  glVertex2f(X0 + WIDTH, TOP - height);  glVertex2f(X0, TOP - height);
        glEnd();
        float y = TOP - 4;
        glColor3f(1, 1, 1);        draw_text(X0 + 6, y, "MENU    F1 HIDE", PX);  y -= LINE;
        glColor3f(0.7f, 0.7f, 0.75f);
        draw_text(X0 + 6, y, "TAB GROUP   [ ] LINE   - = CHANGE", PX);  y -= LINE;
''',
  r'''        const float height = LINE * (4 + (float)mine.size()) + 8;
        glColor3f(0.01f, 0.04f, 0.06f);  glBegin(GL_QUADS);
        glVertex2f(X0, TOP);  glVertex2f(X0 + WIDTH, TOP);  glVertex2f(X0 + WIDTH, TOP - height);  glVertex2f(X0, TOP - height);
        glEnd();
        float y = TOP - 4;
        glColor3f(0.25f, 0.95f, 1.0f);  draw_text(X0 + 6, y, "MENU    F1 HIDE", PX);  y -= LINE;
        glColor3f(0.40f, 0.65f, 0.72f);
        draw_text(X0 + 6, y, "TAB GROUP   [ ] LINE   - = CHANGE", PX);  y -= LINE;
'''),
 (r'''            if (k == line) {
                glColor3f(0.18f, 0.30f, 0.55f);  glBegin(GL_QUADS);
                glVertex2f(X0 + 2, y + 1);  glVertex2f(X0 + WIDTH - 2, y + 1);  glVertex2f(X0 + WIDTH - 2, y - LINE + 3);  glVertex2f(X0 + 2, y - LINE + 3);
''',
  r'''            if (k == line) {
                glColor3f(0.03f, 0.28f, 0.36f);  glBegin(GL_QUADS);
                glVertex2f(X0 + 2, y + 1);  glVertex2f(X0 + WIDTH - 2, y + 1);  glVertex2f(X0 + WIDTH - 2, y - LINE + 3);  glVertex2f(X0 + 2, y - LINE + 3);
'''),
], done_mark='glColor3f(0.25f, 0.95f, 1.0f);  draw_text(X0 + 6, y, "MENU    F1 HIDE", PX);  y -= LINE;')

patch('viewer/vehicle_panel.h', [
 (r'''#if IMGUI_VERSION_NUM >= 19200
    ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 1.5f);
    ImGui::TextColored(colour, "%s", value);
''',
  r'''#if IMGUI_VERSION_NUM >= 19200
    ImGui::PushFont(gui::fonts().title, ImGui::GetStyle().FontSizeBase * 1.45f);
    ImGui::TextColored(colour, "%s", value);
'''),
], done_mark='ImGui::PushFont(gui::fonts().title, ImGui::GetStyle().FontSizeBase * 1.45f);')

patch('viewer/drone_model.h', [
 (r'''inline constexpr int N_THEMES = 4;
enum Model { WIRE = 0, CAMERA, RACER, DUCTED, HEAVY, X500, N_MODELS };      // X500 is the real mesh look, drawn by drone_draw.h
inline const char* const MODEL_NAMES[] = {"WIREFRAME", "CAMERA DRONE", "RACER", "DUCTED WHOOP", "HEAVY LIFT", "PX4 X500 MESH"};
inline const char* const THEME_NAMES[] = {THEMES[0].name, THEMES[1].name, THEMES[2].name, THEMES[3].name};
''',
  r'''inline constexpr int N_THEMES = 4;
enum Model { WIRE = 0, CAMERA, RACER, DUCTED, HEAVY, X500, VISION, N_MODELS };      // X500 is the real mesh look, drawn by drone_draw.h
inline const char* const MODEL_NAMES[] = {"WIREFRAME", "CAMERA DRONE", "RACER", "DUCTED WHOOP", "HEAVY LIFT", "PX4 X500 MESH", "PX4 VISION (NEON)"};
inline const char* const THEME_NAMES[] = {THEMES[0].name, THEMES[1].name, THEMES[2].name, THEMES[3].name};
'''),
], done_mark='inline const char* const MODEL_NAMES[] = {"WIREFRAME", "CAMERA DRONE", "RACER", "DUCTED WHOOP", "HEAVY LIFT", "PX4 X500 MESH", "PX4 VISION (NEON)"};')

patch('viewer/flight_viewer.cpp', [
 (r'''#include <cstdio>
#include <cstring>
''',
  r'''#include <cstdio>
#include <cstdlib>
#include <cstring>
'''),
 (r'''#include "flight_panel.h"
#ifdef HAVE_MAVLINK
''',
  r'''#include "flight_panel.h"
#include "hud.h"
#include "neon.h"
#ifdef HAVE_MAVLINK
'''),
 (r'''    glfwWindowHint(GLFW_SAMPLES, 4);                       // smooth edges: each pixel is sampled 4 times
    GLFWwindow* win = glfwCreateWindow(1000, 700, "flight viewer", nullptr, nullptr);
    if (!win) { std::fprintf(stderr, "cannot open window\n"); glfwTerminate(); return 1; }
''',
  r'''    glfwWindowHint(GLFW_SAMPLES, 4);                       // smooth edges: each pixel is sampled 4 times
    GLFWwindow* win = glfwCreateWindow(1280, 800, "flight viewer", nullptr, nullptr);
    if (!win) { std::fprintf(stderr, "cannot open window\n"); glfwTerminate(); return 1; }
'''),
 (r'''    // The look of the drone: V (or the LOOK lines of the menu) picks the model, P the colours. The models are only a picture.
    double look_model = dm::CAMERA, look_theme = 0;
    dm::Rig rig{};
''',
  r'''    // The look of the drone: V (or the LOOK lines of the menu) picks the model, P the colours. The models are only a picture.
    double look_model = dm::VISION, look_theme = 0;       // the neon PX4 Vision look (falls back to the camera drone if its files are missing: run tools/get_assets.sh)
    bool show_hud = true, neon_scene = true;                // F2 hides the head-up display, F3 switches between the neon scene and the daylight scene
    dm::Rig rig{};
'''),
 (r'''            if (pressed_once(GLFW_KEY_F1)) menu.visible = !menu.visible;
            if (pressed_once(GLFW_KEY_TAB)) menu.next_group();
''',
  r'''            if (pressed_once(GLFW_KEY_F1)) menu.visible = !menu.visible;
            if (pressed_once(GLFW_KEY_F2)) show_hud = !show_hud;
            if (pressed_once(GLFW_KEY_F3)) neon_scene = !neon_scene;
            if (pressed_once(GLFW_KEY_TAB)) menu.next_group();
'''),
 (r'''        glViewport(0, 0, w, h);
        glClearColor(0.53f, 0.81f, 0.92f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        if ((int)look_model != dm::WIRE) dm::draw_sky();        // a blue-to-haze sky behind everything

''',
  r'''        glViewport(0, 0, w, h);
        const bool neon_on = neon_scene && (int)look_model != dm::WIRE;
        if (neon_on) glClearColor(0.004f, 0.010f, 0.028f, 1.0f);  else glClearColor(0.53f, 0.81f, 0.92f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
        if (neon_on) neon::sky();
        else if ((int)look_model != dm::WIRE) dm::draw_sky();   // a blue-to-haze sky behind everything

'''),
 (r'''
        if ((int)look_model != dm::WIRE) dm::draw_ground();     // a filled ground under the grid lines
        draw_grid(40);
        draw_axes();
        if ((int)look_model == dm::WIRE) draw_drone(qp, s.pos, s.q);
''',
  r'''
        if (neon_on) { neon::grid(cam.x, cam.z);  neon::origin_marks(glfwGetTime()); }
        else {
            if ((int)look_model != dm::WIRE) dm::draw_ground();     // a filled ground under the grid lines
            draw_grid(40);
            draw_axes();
        }
        if ((int)look_model == dm::WIRE) draw_drone(qp, s.pos, s.q);
'''),
 (r'''            dd::draw_any((int)look_model, (int)look_theme, rig, s.pos, s.q);
        }
''',
  r'''            dd::draw_any((int)look_model, (int)look_theme, rig, s.pos, s.q);
            if (neon_on) neon::beacon(s.pos, glfwGetTime());
        }
'''),
 (r'''        gui::frame_begin();                             // the new panels go over the old menu
        gui::flight_panel(*flight, -s.pos.z, (float)w);  // arm, take off, hold, land
''',
  r'''        gui::frame_begin();                             // the new panels go over the old menu
        if (show_hud) {                                 // the head-up display goes behind the panels
            gui::Hud hud;
            hud.roll_rad = te.roll;  hud.pitch_rad = te.pitch;  hud.yaw_rad = te.yaw;
            hud.height_m = std::max(0.0, -s.pos.z - qp.leg_drop_m);  hud.climb_mps = -s.vel.z;  hud.speed_mps = std::hypot(s.vel.x, s.vel.y);
            hud.volts = hal->sim().volts();
            hud.charge_frac = qp.battery.capacity_ah > 0 ? std::max(0.0, s.charge_ah) / qp.battery.capacity_ah : 1.0;
            hud.armed = flight->armed();
            switch (flight->mode()) {
                case Flight::Mode::TakingOff: hud.mode = "TAKEOFF";  break;
                case Flight::Mode::Hold:      hud.mode = "HOLD";     break;
                case Flight::Mode::Landing:   hud.mode = "LAND";     break;
                case Flight::Mode::Landed:    hud.mode = "LANDED";   break;
                default:                      hud.mode = "STICK";    break;
            }
            gui::hud_draw(hud, (float)w, (float)h);
        }
        gui::flight_panel(*flight, -s.pos.z, (float)w);  // arm, take off, hold, land
'''),
 (r'''
        glfwSwapBuffers(win);
''',
  r'''
        if (const char* shot = std::getenv("VIEWER_SHOT")) {      // test helper: VIEWER_SHOT=file.ppm saves one picture of the window after 150 frames, then quits
            static int frames = 0;
            if (++frames == 150) {
                std::vector<unsigned char> px((size_t)w * h * 3), flip((size_t)w * h * 3);
                glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
                for (int y = 0; y < h; ++y) std::memcpy(&flip[(size_t)y * w * 3], &px[(size_t)(h - 1 - y) * w * 3], (size_t)w * 3);
                if (FILE* f = std::fopen(shot, "wb")) { std::fprintf(f, "P6\n%d %d\n255\n", w, h);  std::fwrite(flip.data(), 1, flip.size(), f);  std::fclose(f); }
                break;
            }
        }
        glfwSwapBuffers(win);
'''),
], done_mark='double look_model = dm::VISION, look_theme = 0;       // the neon PX4 Vision look (falls back to the camera drone if its files are missing: run tools/get_assets.sh)')

patch('tools/drone_photo.cpp', [
 (r'''    const double S = dm::nearest_spacing(rig), height = 0.55 * S + 0.25;
    const double dist = (model == dm::X500 ? 3.4 : 2.2) * S, yaw = yaw_deg * 3.14159265358979 / 180, pitch = pitch_deg * 3.14159265358979 / 180;
    const double aim = height + (model == dm::X500 ? 0.35 * S : 0.0);   // the real mesh has tall legs: aim a little higher
    look_at(dist * std::cos(pitch) * std::sin(yaw), aim + dist * std::sin(pitch), dist * std::cos(pitch) * std::cos(yaw), 0, aim, 0);
''',
  r'''    const double S = dm::nearest_spacing(rig), height = 0.55 * S + 0.25;
    const double dist = (model == dm::X500 ? 3.4 : model == dm::VISION ? 3.0 : 2.2) * S, yaw = yaw_deg * 3.14159265358979 / 180, pitch = pitch_deg * 3.14159265358979 / 180;
    const double aim = height + (model == dm::X500 ? 0.35 * S : model == dm::VISION ? 0.15 * S : 0.0);   // the real mesh has tall legs: aim a little higher
    look_at(dist * std::cos(pitch) * std::sin(yaw), aim + dist * std::sin(pitch), dist * std::cos(pitch) * std::cos(yaw), 0, aim, 0);
'''),
 (r'''    }
    if (model < 1 || model >= dm::N_MODELS || theme < 0 || theme >= dm::N_THEMES || W < 100 || H < 100 || W > 4000 || H > 4000) { std::puts("ERROR   --model must be 1..5, --theme 0..3, size 100..4000"); return 2; }
    dm::Rig rig{};
''',
  r'''    }
    if (model < 1 || model >= dm::N_MODELS || theme < 0 || theme >= dm::N_THEMES || W < 100 || H < 100 || W > 4000 || H > 4000) { std::puts("ERROR   --model must be 1..6, --theme 0..3, size 100..4000"); return 2; }
    dm::Rig rig{};
'''),
], done_mark='if (model < 1 || model >= dm::N_MODELS || theme < 0 || theme >= dm::N_THEMES || W < 100 || H < 100 || W > 4000 || H > 4000) { std::puts("ERROR   --model must be 1..6, --theme 0..3, size 100..4000"); return 2; }')
