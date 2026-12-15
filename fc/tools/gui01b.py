#!/usr/bin/env python3
# GUI upgrade, part 2: patches viewer/flight_viewer.cpp with single-line anchors (tolerant of small differences).
# Safe: nothing is written unless EVERY anchor is found exactly once; a file that already has the change is skipped; backup .bak_gui01b.
import sys, shutil
p = 'viewer/flight_viewer.cpp'
s = open(p).read()
if 'neon_on' in s:
    print(p, ': already applied, skipped'); sys.exit(0)
E = []   # (old, new)
E.append(('#include <cstdio>\n', '#include <cstdio>\n#include <cstdlib>\n'))
E.append(('#include "flight_panel.h"\n', '#include "flight_panel.h"\n#include "hud.h"\n#include "neon.h"\n'))
E.append(('glfwCreateWindow(1000, 700,', 'glfwCreateWindow(1280, 800,'))
E.append(('double look_model = dm::CAMERA, look_theme = 0;',
          'double look_model = dm::VISION, look_theme = 0;       // the neon PX4 Vision look (falls back to the camera drone if its files are missing)\n'
          '    bool show_hud = true, neon_scene = true;                // F2 hides the head-up display, F3 switches between the neon scene and the daylight scene'))
E.append(('if (pressed_once(GLFW_KEY_F1)) menu.visible = !menu.visible;',
          'if (pressed_once(GLFW_KEY_F1)) menu.visible = !menu.visible;\n'
          '            if (pressed_once(GLFW_KEY_F2)) show_hud = !show_hud;\n'
          '            if (pressed_once(GLFW_KEY_F3)) neon_scene = !neon_scene;'))
E.append(('glClearColor(0.53f, 0.81f, 0.92f, 1.0f);',
          'const bool neon_on = neon_scene && (int)look_model != dm::WIRE;\n'
          '        if (neon_on) glClearColor(0.004f, 0.010f, 0.028f, 1.0f);  else glClearColor(0.53f, 0.81f, 0.92f, 1.0f);'))
E.append(('glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);', 'glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);'))
E.append(('if ((int)look_model != dm::WIRE) dm::draw_sky();', 'if (neon_on) neon::sky();  else if ((int)look_model != dm::WIRE) dm::draw_sky();'))
E.append(('if ((int)look_model != dm::WIRE) dm::draw_ground();',
          'if (neon_on) { neon::grid(cam.x, cam.z);  neon::origin_marks(glfwGetTime()); }\n'
          '        if (!neon_on && (int)look_model != dm::WIRE) dm::draw_ground();'))
E.append(('draw_grid(40);', 'if (!neon_on) draw_grid(40);'))
E.append(('draw_axes();', 'if (!neon_on) draw_axes();'))
E.append(('dd::draw_any((int)look_model, (int)look_theme, rig, s.pos, s.q);',
          'dd::draw_any((int)look_model, (int)look_theme, rig, s.pos, s.q);\n'
          '            if (neon_on) neon::beacon(s.pos, glfwGetTime());'))
E.append(('gui::flight_panel(*flight, -s.pos.z, (float)w);',
 '''if (show_hud) {                                 // the head-up display goes behind the panels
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
        gui::flight_panel(*flight, -s.pos.z, (float)w);'''))
E.append(('glfwSwapBuffers(win);',
 '''if (const char* shot = std::getenv("VIEWER_SHOT")) {      // test helper: VIEWER_SHOT=file.ppm saves one picture after 150 frames, then quits
            static int frames = 0;
            if (++frames == 150) {
                std::vector<unsigned char> px((size_t)w * h * 3), flip((size_t)w * h * 3);
                glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
                for (int y = 0; y < h; ++y) std::memcpy(&flip[(size_t)y * w * 3], &px[(size_t)(h - 1 - y) * w * 3], (size_t)w * 3);
                if (FILE* f = std::fopen(shot, "wb")) { std::fprintf(f, "P6\\n%d %d\\n255\\n", w, h);  std::fwrite(flip.data(), 1, flip.size(), f);  std::fclose(f); }
                break;
            }
        }
        glfwSwapBuffers(win);'''))
bad = [o for o, n in E if s.count(o) != 1]
if bad:
    for o in bad: print('expected 1 match, found', s.count(o), 'for:', o[:70]); 
    sys.exit(1)
for o, n in E: s = s.replace(o, n)
shutil.copy(p, p + '.bak_gui01b')
open(p, 'w').write(s)
print(p, ': patched', len(E), 'changes, backup', p + '.bak_gui01b')
