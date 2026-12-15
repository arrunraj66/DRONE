import sys
p = "viewer/flight_viewer.cpp"
s = open(p).read()
if "dm::draw_model" in s:
    print("already applied: nothing changed"); sys.exit(0)
if "menu.visible" not in s:
    print("STOP: the sensor menu (piece 24) is not in this file yet; apply it first"); sys.exit(1)
edits = []
def rep(old, new): edits.append((old, new))

rep('#include "menu.h"', '#include "drone_model.h"\n#include "menu.h"')

rep('''    bool was_down[GLFW_KEY_LAST + 1] = {};''', '''    // The look of the drone: V (or the LOOK lines of the menu) picks the model, P the colours. The models are only a picture.
    double look_model = dm::CAMERA, look_theme = 0;
    dm::Rig rig{};
    for (int i = 0; i < 4; ++i) { rig.mx[i] = qp.x[i];  rig.my[i] = qp.y[i];  rig.spin[i] = qp.spin[i];  rig.w[i] = 0;  rig.angle[i] = 0; }
    menu.add_choice("LOOK", "MODEL",   &look_model, dm::MODEL_NAMES, dm::N_MODELS);
    menu.add_choice("LOOK", "COLOURS", &look_theme, dm::THEME_NAMES, dm::N_THEMES);
    double prop_clock = glfwGetTime();

    bool was_down[GLFW_KEY_LAST + 1] = {};''')

rep('''            if (menu_changed) restart();
        }
''', '''            if (menu_changed && menu.selected_restarts()) restart();
            if (pressed_once(GLFW_KEY_V)) look_model = (double)(((int)look_model + 1) % dm::N_MODELS);
            if (pressed_once(GLFW_KEY_P)) look_theme = (double)(((int)look_theme + 1) % dm::N_THEMES);
        }
''')

rep('''        draw_grid(40);
        draw_axes();
        draw_drone(qp, s.pos, s.q);
''', '''        if ((int)look_model != dm::WIRE) dm::draw_ground();     // a filled ground under the grid lines
        draw_grid(40);
        draw_axes();
        if ((int)look_model == dm::WIRE) draw_drone(qp, s.pos, s.q);
        else {
            const double now_t = glfwGetTime(), dt_draw = std::min(0.1, now_t - prop_clock);  prop_clock = now_t;
            for (int i = 0; i < 4; ++i) {
                rig.w[i] = s.motor_w[i];
                rig.angle[i] += -rig.spin[i] * rig.w[i] * 0.03 * dt_draw;           // slowed down about 30 times, or it would only flicker; sign: + spin = counter-clockwise
            }
            dm::draw_model((int)look_model, (int)look_theme, rig, s.pos, s.q);
        }
''')

for old, new in edits:
    n = s.count(old)
    if n != 1:
        print("STOP: text found %d times (need exactly 1), nothing changed:\n%s" % (n, old[:90])); sys.exit(1)
for old, new in edits: s = s.replace(old, new)
open(p + ".bak_piece25", "w").write(open(p).read())
open(p, "w").write(s)
print("done: %d edits applied" % len(edits))
