#!/usr/bin/env python3
# payload02.py: piece 61b, the package drop in the BUILD tab and in the simulator. Run from ~/drone_cube/fc:  python3 tools/payload02.py
# All-or-nothing: every change is checked first (the old text must be found exactly once); nothing is written unless all of them can be made.
# Copies are kept as <file>.bak_payload02. Safe to run twice. Needs pieces 60b and 61a first.
import os, shutil, sys

edits = {}

edits["libs/payload.h"] = [(
r'''// ---- the release on the drone ------------------------------------------------------------------------------------------------
''',
r'''// ---- a released load as a moving point ---------------------------------------------------------------------------------------
// The simulator steps this every loop (same equations as fall()). h is the height above the ground, up positive.
struct Drop {
    bool active = false, landed = false, pred_ok = false;
    double n = 0, e = 0, h = 0, vn = 0, ve = 0, vd = 0, t = 0, mass_kg = 0.5, cda_m2 = 0.05, rho = 1.225;
    double pred_n = 0, pred_e = 0;                // where fall() said it would land
    void start(double n0, double e0, double h0, double vn0, double ve0, double vd0, double mass, double cda_value) {
        *this = Drop();
        active = true;  n = n0;  e = e0;  h = h0;  vn = vn0;  ve = ve0;  vd = vd0;  mass_kg = mass;  cda_m2 = cda_value;
    }
    void step(double dt, double wind_north, double wind_east) {
        if (!active || landed || dt <= 0 || mass_kg <= 0) return;
        const int parts = std::max(1, (int)std::ceil(dt / 0.0005 - 1e-9));
        const double d = dt / parts, k = 0.5 * rho * cda_m2 / mass_kg;
        for (int i = 0; i < parts && !landed; ++i) {
            const double rn = vn - wind_north, re = ve - wind_east, rd = vd, sp = std::sqrt(rn * rn + re * re + rd * rd);
            vn -= k * sp * rn * d;   ve -= k * sp * re * d;   vd += (kG - k * sp * rd) * d;
            const double dn = vn * d, de = ve * d, dh = -vd * d;
            if (h + dh <= 0) {
                const double part = h / -dh;
                n += dn * part;  e += de * part;  t += d * part;  h = 0;  landed = true;
            } else { n += dn;  e += de;  h += dh;  t += d; }
        }
    }
};

// ---- the release on the drone ------------------------------------------------------------------------------------------------
''', "struct Drop")]

edits["tests/test_payload.cpp"] = [(
r'''    std::printf("%d passed, %d failed\n", g_pass, g_fail);
''',
r'''    // the stepping version lands where fall() says: 20 m, 10 m/s north, CdA 0.05, then again with a 5 m/s east wind
    {   payload::Drop d;
        d.step(0.0025, 0, 0);
        CHECK(!d.active && d.n == 0, "a drop that was never started does not move");
        d.start(100, 50, 20, 10, 0, 0, 0.5, 0.05);
        int guard = 0;
        while (!d.landed && guard++ < 100000) d.step(0.0025, 0, 0);
        const payload::Fall g = payload::fall(20, 10, 0, 0, 0, 0, 0.5, 0.05);
        CHECK(d.landed && near(d.n - 100, g.north_m, 0.005) && near(d.e, 50, 1e-9) && near(d.t, g.time_s, 0.005), "stepped fall lands where fall() says (same time, same place)");
        const double n_done = d.n;  d.step(0.0025, 0, 0);
        CHECK(d.n == n_done && d.h == 0, "once landed it stays put");
        d.start(0, 0, 20, 10, 0, 0, 0.5, 0.05);
        guard = 0;
        while (!d.landed && guard++ < 100000) d.step(0.0025, 0, 5);
        const payload::Fall gw = payload::fall(20, 10, 0, 0, 0, 5, 0.5, 0.05);
        CHECK(d.landed && near(d.n, gw.north_m, 0.005) && near(d.e, gw.east_m, 0.005), "...and with a wind");
    }

    std::printf("%d passed, %d failed\n", g_pass, g_fail);
''', "payload::Drop d;")]

edits["sim/quadsim/quadsim.h"] = [(
r'''    double amps() const { return amps_; }                      // what the four motors are drawing right now
''',
r'''    double amps() const { return amps_; }                      // what the four motors are drawing right now
    void set_mass(double kg) { if (kg > 0) p_.mass = kg; }     // a load was let go (piece 61b). Only the mass changes: inertia and the thrust numbers stay
''', "set_mass")]

edits["viewer/build_page.h"] = [
(r'''#include "build_apply.h"
''', r'''#include "build_apply.h"
#include "payload.h"
''', '#include "payload.h"'),
(r'''    int a_cmin = 0, a_cmax = 0;
''', r'''    int a_cmin = 0, a_cmax = 0;
    payload::ReleaseDb rel;  std::string rel_id;                                 // the package drop (piece 61b)
    double p_fwd = 0, p_right = 0, p_cd = 1.0, p_area = 0.02;                    // where the load hangs (m), drag coefficient, frontal area (m^2)
    double d_height = 30, d_speed = 8, d_wn = 0, d_we = 0;                       // the drop helper: height, ground speed (flying north), wind blowing north / east (m/s)
    bool drop_clicked = false;                                                   // the DROP NOW button; the viewer reads and clears it
''', "payload::ReleaseDb rel;"),
(r'''    u.saved.clear();
    std::error_code ec;
''', r'''    if (u.problem.empty() && !u.rel.load(u.parts_dir)) u.problem = u.rel.error;
    u.saved.clear();
    std::error_code ec;
''', "u.rel.load"),
(r'''    u.bf.in.frame_mass_g = 512;  u.bf.in.prop_mass_g = 13;  u.bf.in.arm_length_m = 0.25;
''', r'''    u.bf.in.frame_mass_g = 512;  u.bf.in.prop_mass_g = 13;  u.bf.in.arm_length_m = 0.25;
    u.rel_id = "drone_amplified_dropper_mini";
''', "u.rel_id ="),
(r'''    calc.sensors_mass_g = parts::extras_mass(u.sens.others, u.bf.extras, &extras_missing);
''', r'''    calc.sensors_mass_g = parts::extras_mass(u.sens.others, u.bf.extras, &extras_missing);
    const int ri = u.rel.find(u.rel_id);
    const payload::Release rel = ri >= 0 ? u.rel.at((size_t)ri) : payload::Release();
    if (in.payload_mass_g > 0 && rel.mass_g > 0) calc.sensors_mass_g += rel.mass_g;      // the release hardware rides along
''', "const payload::Release rel ="),
(r'''        if (ImGui::CollapsingHeader("SENSORS ON BOARD")) {
''', r'''        if (ImGui::CollapsingHeader("PAYLOAD RELEASE")) {
            ImGui::TextWrapped("Set the load in grams above (Payload). Pick the release here; the load's place and drag decide the balance and where it lands.");
            ImGui::SetNextItemWidth(-FLT_MIN);
            if (ImGui::BeginCombo("##rel", ri >= 0 ? (rel.maker + " " + rel.model).c_str() : "(choose a release)")) {
                for (size_t r = 0; r < u.rel.size(); ++r) { const payload::Release x = u.rel.at(r);  if (ImGui::Selectable((x.maker + " " + x.model).c_str(), x.id == u.rel_id)) u.rel_id = x.id; }
                ImGui::EndCombo();
            }
            if (ri >= 0) {
                ImGui::TextColored(C.cyan, "holds %s   own mass %s   control %s", rel.rated_g >= 0 ? (std::to_string((int)rel.rated_g) + " g").c_str() : "unknown",
                                   rel.mass_g >= 0 ? (std::to_string((int)rel.mass_g) + " g").c_str() : "unknown", rel.control.c_str());
                ImGui::TextDisabled("source: %s", rel.source.c_str());
            }
            num_box("Load hangs this far forward of the centre (negative = behind)", &u.p_fwd, 0.01, -0.5, 0.5, "%.3f m");
            num_box("...and this far to the right (negative = left)", &u.p_right, 0.01, -0.5, 0.5, "%.3f m");
            num_box("Drag coefficient of the load (about 1 for a box, 0.47 a ball)", &u.p_cd, 0.05, 0.05, 3.0, "%.2f");
            num_box("Frontal area of the load (what the air sees)", &u.p_area, 0.005, 0.0005, 5.0, "%.4f m2");
        }
        if (ImGui::CollapsingHeader("SENSORS ON BOARD")) {
''', 'ImGui::CollapsingHeader("PAYLOAD RELEASE")'),
(r'''        ImGui::Spacing();
        heading("SAVE AND LOAD");
''', r'''        if (in.payload_mass_g > 0 && o.ok && o.thrust_max_n > 0) {
            ImGui::Spacing();
            heading("PACKAGE DROP");
            ImGui::Separator();
            const double load_kg = in.payload_mass_g / 1000, bare_kg = o.mass_g / 1000 - load_kg;
            const payload::Balance b = payload::balance(bare_kg, load_kg, u.p_fwd, u.p_right, o.thrust_max_n);
            const payload::Check pc = payload::check(rel, in.payload_mass_g, in.arm_length_m, b);
            ImGui::PushFont(fonts().mono, ImGui::GetStyle().FontSizeBase);
            ImGui::TextColored(C.cyan, "hover with load  %.0f %%   after drop %.0f %%", b.hover_before, b.hover_after);
            ImGui::TextColored(C.cyan, "centre moves     %.1f mm", b.cg_shift_m * 1000);
            ImGui::TextColored(C.cyan, "moment lost      %.3f N m at release", b.jolt_nm);
            ImGui::PopFont();
            for (auto& m : pc.missing) ImGui::TextColored(C.amber, "- %s", m.c_str());
            for (auto& w : pc.warnings) ImGui::TextColored(red, "- %s", w.c_str());
            ImGui::TextDisabled("WHERE TO LET GO");
            num_box("Height above the ground", &u.d_height, 5, 1, 500, "%.0f m");
            num_box("Ground speed (flying north)", &u.d_speed, 1, 0, 40, "%.0f m/s");
            num_box("Wind blowing towards north", &u.d_wn, 1, -20, 20, "%.0f m/s");
            num_box("Wind blowing towards east", &u.d_we, 1, -20, 20, "%.0f m/s");
            const payload::Fall f = payload::fall(u.d_height, u.d_speed, 0, 0, u.d_wn, u.d_we, load_kg, payload::cda(u.p_cd, u.p_area));
            if (f.ok) {
                ImGui::TextColored(C.green, "falls %.1f s, lands at %.1f m/s", f.time_s, f.impact_mps);
                ImGui::TextColored(C.green, "let go %.1f m %s the target and %.1f m %s of it", std::fabs(f.north_m), f.north_m >= 0 ? "before" : "past",
                                   std::fabs(f.east_m), f.east_m >= 0 ? "west" : "east");
            }
            if (ImGui::Button("DROP NOW (key F9)", ImVec2(-FLT_MIN, 0))) u.drop_clicked = true;
            ImGui::PushTextWrapPos(0);  ImGui::TextDisabled("Press FLY THIS BUILD first; the drop only works on a run started by it.");  ImGui::PopTextWrapPos();
        }
        ImGui::Spacing();
        heading("SAVE AND LOAD");
''', 'heading("PACKAGE DROP")'),
]

edits["viewer/flight_viewer.cpp"] = [
(r'''    auto restart = [&]() {                          // new world, new flight code, drone hovering 3 m up
''', r'''    payload::Rig prig;  payload::Drop pdrop;  double pcda = 0.02;      // package drop (piece 61b): the load on its hook, the load falling, its drag area
    auto restart = [&]() {                          // new world, new flight code, drone hovering 3 m up
''', "payload::Rig prig;"),
(r'''        sim_time = 0;  accumulator = 0;  yaw_target = 0;''', r'''        prig.reload();  pdrop = payload::Drop();                                  // the load is back on its hook
        sim_time = 0;  accumulator = 0;  yaw_target = 0;''', "prig.reload();"),
(r'''    bool was_down[GLFW_KEY_LAST + 1] = {};
''', r'''    auto do_drop = [&]() {                          // let the load go (key F9 or the DROP NOW button)
        if (prig.payload_kg <= 0) { std::printf("drop: no load fitted. Set a payload in the BUILD tab and press FLY THIS BUILD\n");  return; }
        if (std::fabs(prig.bare_kg + prig.payload_kg - knobs.mass_kg) > 1e-6) { std::printf("drop: the weight was changed after FLY THIS BUILD. Press FLY THIS BUILD again\n");  return; }
        if (!prig.held) { std::printf("drop: the load is already gone (Space restarts)\n");  return; }
        const QuadState& q0 = hal->sim().s;
        const Vec3 off = rotate(q0.q, Vec3{prig.off_forward_m, prig.off_right_m, 0.05}), at = q0.pos + off, wnd = hal->sim().wind_now();
        const double h = -at.z;
        if (h <= 0.05) { std::printf("drop: the drone is on the ground, nothing to let fall\n");  return; }
        prig.release();  hal->sim().set_mass(prig.mass_kg());
        pdrop.start(at.x, at.y, h, q0.vel.x, q0.vel.y, q0.vel.z, prig.payload_kg, pcda);
        const payload::Fall f = payload::fall(h, q0.vel.x, q0.vel.y, q0.vel.z, wnd.x, wnd.y, prig.payload_kg, pcda);
        pdrop.pred_ok = f.ok;  pdrop.pred_n = at.x + f.north_m;  pdrop.pred_e = at.y + f.east_m;
        std::printf("drop: %.0f g let go at %.1f m, ground speed %.1f m/s. Predicted: %.1f s, lands at north %.1f east %.1f. The drone is now %.3f kg. The stick still holds the old hover throttle, so it climbs until you press X (like any aircraft with no altitude hold)\n",
                    prig.payload_kg * 1000, h, std::hypot(q0.vel.x, q0.vel.y), f.time_s, pdrop.pred_n, pdrop.pred_e, prig.mass_kg());
    };

    bool was_down[GLFW_KEY_LAST + 1] = {};
''', "auto do_drop"),
(r'''        if (pressed_once(GLFW_KEY_SPACE)) restart();
''', r'''        if (pressed_once(GLFW_KEY_SPACE)) restart();
        if (pressed_once(GLFW_KEY_F9) || bui.drop_clicked) { bui.drop_clicked = false;  do_drop(); }
''', "bui.drop_clicked = false"),
(r'''            sim_time += LOOP;
''', r'''            sim_time += LOOP;
            if (pdrop.active && !pdrop.landed) {        // the load falls in the same air as the drone
                const Vec3 w = hal->sim().wind_now();
                pdrop.step(LOOP, w.x, w.y);
                if (pdrop.landed) std::printf("drop: the load landed after %.1f s at north %.1f east %.1f (predicted north %.1f east %.1f, %.1f m apart)\n",
                                              pdrop.t, pdrop.n, pdrop.e, pdrop.pred_n, pdrop.pred_e, std::hypot(pdrop.n - pdrop.pred_n, pdrop.e - pdrop.pred_e));
            }
''', "the load falls in the same air"),
(r'''        if (pager.cur == 4 && sub_world == 2) gui::world_editor_overlay(wed, world, glfwGetTime());''',
r'''        if (prig.payload_kg > 0) {                  // the load: a green cross on its hook, an orange one falling; a white cross on the ground where the maths says it lands
            glDisable(GL_LIGHTING);  glDisable(GL_BLEND);  glDisable(GL_TEXTURE_2D);  glDisable(GL_DEPTH_TEST);  glLineWidth(3);      // on top of the model, so a load inside it can be seen
            auto cross = [](Vec3 at, double half, float r, float g, float b) {
                const GlPoint c = ned_to_gl(at);  const float h = (float)half;
                glColor3f(r, g, b);  glBegin(GL_LINES);
                glVertex3f(c.x - h, c.y, c.z);  glVertex3f(c.x + h, c.y, c.z);  glVertex3f(c.x, c.y - h, c.z);  glVertex3f(c.x, c.y + h, c.z);  glVertex3f(c.x, c.y, c.z - h);  glVertex3f(c.x, c.y, c.z + h);
                glEnd();
            };
            if (prig.held) cross(s.pos + rotate(s.q, Vec3{prig.off_forward_m, prig.off_right_m, 0.08}), 0.10, 0.6f, 1.0f, 0.2f);
            else if (pdrop.active) cross(Vec3{pdrop.n, pdrop.e, -pdrop.h}, 0.15, 1.0f, 0.55f, 0.1f);
            if (pdrop.active && pdrop.pred_ok) cross(Vec3{pdrop.pred_n, pdrop.pred_e, -0.03}, 0.4, 1.0f, 1.0f, 1.0f);
            glLineWidth(1);  glEnable(GL_DEPTH_TEST);
        }
        if (pager.cur == 4 && sub_world == 2) gui::world_editor_overlay(wed, world, glfwGetTime());''', "a white cross on the ground where"),
(r'''                        if (gui::build_panel(bui, knobs, &fly_knobs) && live) { knobs = fly_knobs;  apply_vehicle(nullptr, true);  restart(); }
''', r'''                        if (gui::build_panel(bui, knobs, &fly_knobs) && live) {
                            knobs = fly_knobs;  apply_vehicle(nullptr, true);
                            prig.payload_kg = bui.bf.in.payload_mass_g / 1000;  prig.bare_kg = knobs.mass_kg - prig.payload_kg;      // the drop works on this build
                            prig.off_forward_m = bui.p_fwd;  prig.off_right_m = bui.p_right;  pcda = payload::cda(bui.p_cd, bui.p_area);
                            restart();
                        }
''', "prig.payload_kg = bui.bf"),
]

plan = []
for path, ops in edits.items():
    if not os.path.exists(path):
        print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ? did you run pieces 60b and 61a first ?)");  sys.exit(1)
    text = open(path).read()
    new = text
    for old, rep, marker in ops:
        if marker in new:
            print(f"{path} : '{marker[:40]}' already done");  continue
        if new.count(old) != 1:
            print(f"{path} : NOT changed. The text to replace was found {new.count(old)} times, need 1:\n   {old.strip()[:90]}");  sys.exit(1)
        new = new.replace(old, rep)
    plan.append((path, text, new))

for path, text, new in plan:
    if new != text:
        shutil.copy(path, path + ".bak_payload02")
        open(path, "w").write(new)
        print(f"{path} : patched")
print("payload02: done")
