// build_page.h: the BUILD tab of the VEHICLE page (piece 60b). Pick a motor, an ESC, a battery, an arm tube and some sensors from the catalogue
// (config/parts/*.csv); the totals, warnings and arm strength update at once; "FLY THIS" hands the numbers to the simulator.
// All the arithmetic is in build_calc.h / build_apply.h (tested); this file only draws and collects clicks.
#pragma once
#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>
#include "build_apply.h"
#include "payload.h"
#include "prop_catalogue.h"
#include "drone_pages.h"

namespace gui {

struct BuildUi {
    parts::Library lib;  parts::SensorDb sens;
    std::string parts_dir, builds_dir, problem, msg;
    parts::BuildFile bf;  parts::BuildOut out;
    std::vector<std::string> notes, saved;               // why FLY THIS says no (or what it kept); the .build files found
    char name[48] = "My build", note[96] = "", filter[40] = "";
    char a_maker[48] = "", a_model[48] = "", a_prop[32] = "", a_esc[48] = "";   // the "add a motor" form
    double a_kv = 0, a_mass = 0, a_claim = 0, a_rmohm = 0;
    int a_cmin = 0, a_cmax = 0;
    parts::PropDb props;  std::string prop_id;                                   // the propeller catalogue (piece 62b); empty prop_id = your own mass number
    payload::ReleaseDb rel;  std::string rel_id;                                 // the package drop (piece 61b)
    double p_fwd = 0, p_right = 0, p_cd = 1.0, p_area = 0.02;                    // where the load hangs (m), drag coefficient, frontal area (m^2)
    double d_height = 30, d_speed = 8, d_wn = 0, d_we = 0;                       // the drop helper: height, ground speed (flying north), wind blowing north / east (m/s)
    bool drop_clicked = false;                                                   // the DROP NOW button; the viewer reads and clears it
};

inline std::string lower_text(std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c);  return s; }

inline void build_reload(BuildUi& u) {
    u.problem.clear();
    if (!u.lib.load(u.parts_dir) || !u.sens.load(u.parts_dir)) u.problem = u.lib.error.empty() ? u.sens.error : u.lib.error;
    if (u.problem.empty() && !u.rel.load(u.parts_dir)) u.problem = u.rel.error;
    if (u.problem.empty() && !u.props.load(u.parts_dir)) u.problem = u.props.error;
    u.saved.clear();
    std::error_code ec;
    for (auto& e : std::filesystem::directory_iterator(u.builds_dir, ec)) if (e.path().extension() == ".build") u.saved.push_back(e.path().filename().string());
    std::sort(u.saved.begin(), u.saved.end());
}

// config_dir ends with '/' (the folder of vehicle.cfg). The first build is the example of piece 59c.
inline void build_init(BuildUi& u, const std::string& config_dir) {
    u.parts_dir = config_dir + "parts";  u.builds_dir = config_dir + "builds";
    u.bf.in.motor_id = "tmotor_air2216ii_920";  u.bf.in.battery_id = "turnigy_5000_4s_25c";  u.bf.in.material_id = "carbon_laminate";
    u.bf.in.frame_mass_g = 512;  u.bf.in.prop_mass_g = 13;  u.bf.in.arm_length_m = 0.25;
    u.rel_id = "drone_amplified_dropper_mini";
    build_reload(u);
}

inline std::string motor_label(const parts::Motor& m) {
    char b[160];
    std::snprintf(b, sizeof b, "%s %s  %.0f KV%s", m.maker.c_str(), m.model.c_str(), m.kv, m.tag == "user" ? "  [yours]" : "");
    return b;
}

// A number box with a name above it; keeps the value inside [lo, hi].
inline void num_box(const char* name, double* v, double step, double lo, double hi, const char* fmt) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.55f, 0.58f, 0.63f, 1));
    ImGui::TextUnformatted(name);
    ImGui::PopStyleColor();
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::PushID(v);
    ImGui::InputDouble("##n", v, step, step * 10, fmt);
    ImGui::PopID();
    *v = std::min(std::max(*v, lo), hi);
}

inline bool build_panel(BuildUi& u, const VehicleKnobs& now, VehicleKnobs* fly) {
    const ImVec2 DS = ImGui::GetIO().DisplaySize;
    const float s = fonts().scale;
    const Colours& C = col();
    const ImVec4 red(1.0f, 0.42f, 0.42f, 1);
    bool fly_now = false;
    parts::BuildIn& in = u.bf.in;
    in.motors = 4;                                           // the simulator flies a quad

    // ---- the result for what is picked now (cheap: a few multiplications)
    std::vector<std::string> extras_missing;
    parts::BuildIn calc = in;
    calc.sensors_mass_g = parts::extras_mass(u.sens.others, u.bf.extras, &extras_missing);
    const int ri = u.rel.find(u.rel_id);
    const payload::Release rel = ri >= 0 ? u.rel.at((size_t)ri) : payload::Release();
    if (in.payload_mass_g > 0 && rel.mass_g > 0) calc.sensors_mass_g += rel.mass_g;      // the release hardware rides along
    u.out = parts::BuildOut();
    if (u.problem.empty()) { u.out = parts::evaluate(u.lib, calc);  for (auto& m : extras_missing) u.out.missing.push_back(m); }

    if (panel_begin("PARTS", ImVec2(24, top_margin()), ImVec2(0, 0), 470)) {
        if (!u.problem.empty()) {
            ImGui::TextColored(red, "The parts files could not be read:");
            ImGui::TextWrapped("%s", u.problem.c_str());
            if (ImGui::Button("Read them again")) build_reload(u);
        } else {
        ImGui::BeginChild("##bparts", ImVec2(0, DS.y - top_margin() - 70 * s), false);
        const parts::Motor* cm = u.lib.db.motor(in.motor_id);
        heading("MOTOR");
        ImGui::Separator();
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::BeginCombo("##motor", cm ? motor_label(*cm).c_str() : "(choose a motor)")) {
            ImGui::SetNextItemWidth(-FLT_MIN);
            ImGui::InputTextWithHint("##flt", "type to filter: maker, model or KV", u.filter, sizeof u.filter);
            const std::string f = lower_text(u.filter);
            for (const parts::Motor& m : u.lib.db.motors) {
                const std::string lbl = motor_label(m);
                if (!f.empty() && lower_text(lbl).find(f) == std::string::npos) continue;
                if (ImGui::Selectable(lbl.c_str(), m.id == in.motor_id)) in.motor_id = m.id;
            }
            ImGui::EndCombo();
        }
        if (cm) {
            const double tn = parts::max_thrust_n(u.lib.db, *cm);
            char l1[160], l2[160];
            std::snprintf(l1, sizeof l1, "mass %s   max thrust %s", parts::known(cm->mass_g) ? (std::to_string((int)cm->mass_g) + " g").c_str() : "unknown",
                          tn > 0 ? (std::to_string((int)std::lround(tn * 10) / 10) + "." + std::to_string((int)std::lround(tn * 10) % 10) + " N").c_str() : "unknown");
            std::snprintf(l2, sizeof l2, "cells %s   prop %s   maker's ESC %s", parts::known(cm->cells_min) ? (std::to_string(cm->cells_min) + "-" + std::to_string(cm->cells_max) + "S").c_str() : "?",
                          cm->prop.empty() ? "?" : cm->prop.c_str(), cm->esc.empty() ? "?" : cm->esc.c_str());
            ImGui::TextColored(C.cyan, "%s", l1);
            ImGui::TextColored(C.cyan, "%s", l2);
            const bool trusted = cm->tag.rfind("table", 0) == 0;
            ImGui::TextColored(trusted ? C.green : C.amber, "numbers: %s", cm->tag == "user" ? "yours (nobody checked them)" : trusted ? "from the maker's test table" : cm->tag == "maker" ? "from the maker's page" : "from a shop page only");
            ImGui::TextDisabled("source: %s", cm->source.c_str());
        }
        ImGui::Spacing();
        heading("ESC (SPEED CONTROLLER)");
        ImGui::Separator();
        const parts::Esc* ce = in.esc_model.empty() ? nullptr : u.lib.db.esc_by_model(in.esc_model);
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::BeginCombo("##esc", ce ? (ce->maker + " " + ce->model).c_str() : "(none chosen)")) {
            if (ImGui::Selectable("(none chosen)", in.esc_model.empty())) in.esc_model.clear();
            for (const parts::Esc& e : u.lib.db.escs) if (ImGui::Selectable((e.maker + " " + e.model).c_str(), e.model == in.esc_model)) in.esc_model = e.model;
            ImGui::EndCombo();
        }
        if (cm && !cm->esc.empty() && u.lib.db.esc_by_model(cm->esc) && cm->esc != in.esc_model && ImGui::Button(("Use the maker's choice: " + cm->esc).c_str())) in.esc_model = cm->esc;
        ImGui::Spacing();
        heading("BATTERY");
        ImGui::Separator();
        const int bi = u.lib.batteries.find(in.battery_id);
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::BeginCombo("##batt", bi >= 0 ? (u.lib.batteries.str((size_t)bi, "maker") + " " + u.lib.batteries.str((size_t)bi, "model")).c_str() : "(choose a battery)")) {
            for (size_t r = 0; r < u.lib.batteries.rows.size(); ++r)
                if (ImGui::Selectable((u.lib.batteries.str(r, "maker") + " " + u.lib.batteries.str(r, "model")).c_str(), u.lib.batteries.rows[r][0] == in.battery_id)) in.battery_id = u.lib.batteries.rows[r][0];
            ImGui::EndCombo();
        }
        ImGui::Spacing();
        heading("FRAME, ARMS AND LOAD");
        ImGui::Separator();
        num_box("Arm length (centre to a motor)", &in.arm_length_m, 0.01, 0.05, 0.80, "%.3f m");
        num_box("Arm tube: outside diameter", &in.tube_od_mm, 0.5, 4, 60, "%.1f mm");
        num_box("Arm tube: inside diameter (0 = solid rod)", &in.tube_id_mm, 0.5, 0, in.tube_od_mm - 0.5, "%.1f mm");
        const int mi = u.lib.materials.find(in.material_id);
        ImGui::TextDisabled("Arm material");
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::BeginCombo("##mat", mi >= 0 ? u.lib.materials.str((size_t)mi, "name").c_str() : "(choose a material)")) {
            for (size_t r = 0; r < u.lib.materials.rows.size(); ++r)
                if (ImGui::Selectable(u.lib.materials.str(r, "name").c_str(), u.lib.materials.rows[r][0] == in.material_id)) in.material_id = u.lib.materials.rows[r][0];
            ImGui::EndCombo();
        }
        num_box("Frame mass (plates, arms, screws, wires)", &in.frame_mass_g, 10, 0, 20000, "%.0f g");
        {   const int pri = u.props.find(u.prop_id);
            const parts::Propeller pr = pri >= 0 ? u.props.at((size_t)pri) : parts::Propeller();
            ImGui::TextDisabled("Propeller (size and mass only: thrust and power still come from the motor's test table)");
            ImGui::SetNextItemWidth(-FLT_MIN);
            if (ImGui::BeginCombo("##prop", pri >= 0 ? (pr.maker + " " + pr.model).c_str() : "(my own mass number)")) {
                if (ImGui::Selectable("(my own mass number)", pri < 0)) u.prop_id.clear();
                for (size_t r = 0; r < u.props.size(); ++r) {
                    const parts::Propeller x = u.props.at(r);
                    if (ImGui::Selectable((x.maker + " " + x.model).c_str(), x.id == u.prop_id)) { u.prop_id = x.id;  if (x.mass_g > 0) in.prop_mass_g = x.mass_g; }
                }
                ImGui::EndCombo();
            }
            if (pri >= 0) {
                ImGui::TextColored(C.cyan, "%.1f inch, pitch %.1f, %.0f blades, %s", pr.diameter_in, pr.pitch_in, pr.blades, pr.material.empty() ? "material not listed" : pr.material.c_str());
                ImGui::TextDisabled("source: %s", pr.source.c_str());
                if (pr.mass_g < 0) ImGui::TextColored(red, "its mass is not known: type one below");
            }
        }
        num_box("One propeller (mass)", &in.prop_mass_g, 1, 0, 500, "%.1f g");
        num_box("Payload (a carried load)", &in.payload_mass_g, 10, 0, 20000, "%.0f g");
        ImGui::Spacing();
        if (ImGui::CollapsingHeader("PAYLOAD RELEASE")) {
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
            for (size_t r = 0; r < u.sens.others.rows.size(); ++r) {
                const std::string id = u.sens.others.rows[r][0];
                auto it = std::find(u.bf.extras.begin(), u.bf.extras.end(), id);
                bool on = it != u.bf.extras.end();
                const double m = u.sens.others.val(r, "mass_g");
                const std::string lbl = u.sens.others.str(r, "maker") + " " + u.sens.others.str(r, "model") + "  (" + u.sens.others.str(r, "kind") + ", " +
                                        (parts::known(m) ? std::to_string((int)std::lround(m)) + " g" : std::string("no mass listed")) + ")";
                if (ImGui::Checkbox(lbl.c_str(), &on)) { if (on) u.bf.extras.push_back(id);  else u.bf.extras.erase(it); }
            }
            ImGui::TextDisabled("The flight controller board is not in this list: put its mass into the frame mass.");
        }
        if (ImGui::CollapsingHeader("ADD YOUR OWN MOTOR")) {
            ImGui::TextWrapped("Saved into %s/my_motors.csv. Leave a number at 0 when you do not know it: it stays unknown, and the build tells you.", u.parts_dir.c_str());
            ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::InputTextWithHint("##am", "maker", u.a_maker, sizeof u.a_maker);
            ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::InputTextWithHint("##amo", "model, for example 2306", u.a_model, sizeof u.a_model);
            num_box("KV (rpm per volt)", &u.a_kv, 10, 0, 9999, "%.0f");
            num_box("Mass of the motor (0 = unknown)", &u.a_mass, 1, 0, 5000, "%.0f g");
            num_box("Maker's maximum thrust (0 = unknown)", &u.a_claim, 50, 0, 100000, "%.0f g");
            num_box("Winding resistance (0 = unknown)", &u.a_rmohm, 5, 0, 5000, "%.0f mohm");
            ImGui::SetNextItemWidth(120 * s);  ImGui::InputInt("Cells, lowest (0 = unknown)", &u.a_cmin);
            ImGui::SetNextItemWidth(120 * s);  ImGui::InputInt("Cells, highest", &u.a_cmax);
            ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::InputTextWithHint("##ap", "recommended propeller", u.a_prop, sizeof u.a_prop);
            ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::InputTextWithHint("##ae", "recommended ESC (as written in the ESC list)", u.a_esc, sizeof u.a_esc);
            if (ImGui::Button("Add this motor")) {
                parts::MotorDraft d;
                d.maker = u.a_maker;  d.model = u.a_model;  d.prop = u.a_prop;  d.esc = u.a_esc;  d.kv = u.a_kv;
                if (u.a_mass > 0) d.mass_g = u.a_mass;
                if (u.a_claim > 0) d.claim_thrust_g = u.a_claim;
                if (u.a_rmohm > 0) d.r_mohm = u.a_rmohm;
                if (u.a_cmin > 0) d.cells_min = u.a_cmin;
                if (u.a_cmax > 0) d.cells_max = u.a_cmax;
                std::string err;
                if (parts::motor_append(u.parts_dir, d, u.lib.db, &err)) { in.motor_id = parts::make_motor_id(d);  build_reload(u);  u.msg = "added " + in.motor_id + " and picked it"; }
                else u.msg = err;
            }
        }
        ImGui::EndChild();
        }
    }
    ImGui::End();

    if (panel_begin("YOUR BUILD", ImVec2(DS.x - 24, top_margin()), ImVec2(1, 0), 420)) {
        const parts::BuildOut& o = u.out;
        heading("PLAN VIEW");
        ImGui::Separator();
        VehicleKnobs pk = now;  pk.arm_m = in.arm_length_m;
        drone_plan(pk, 0, 380 * s, 190 * s);
        ImGui::Spacing();
        char a[32], b[32], c[32];
        if (o.thrust_to_weight > 0) std::snprintf(a, sizeof a, "%.2f", o.thrust_to_weight);  else std::snprintf(a, sizeof a, "?");
        if (o.hover_percent > 0) std::snprintf(b, sizeof b, "%.0f %%", o.hover_percent);  else std::snprintf(b, sizeof b, "?");
        if (o.endurance_min > 0) std::snprintf(c, sizeof c, "%.0f min", o.endurance_min);  else std::snprintf(c, sizeof c, "?");
        card("thrust / weight", a, o.thrust_to_weight >= 2 ? C.green : red);
        ImGui::SameLine(0, 28 * s);
        card("hover throttle", b, ImVec4(0.90f, 0.92f, 0.94f, 1));
        ImGui::SameLine(0, 28 * s);
        card("hover time", c, ImVec4(0.90f, 0.92f, 0.94f, 1));
        ImGui::Spacing();
        ImGui::Separator();
        VehicleKnobs k;
        u.notes.clear();
        const bool can = u.problem.empty() && parts::knobs_from_build(u.lib, calc, o, now, &k, &u.notes);
        ImGui::BeginDisabled(!can);
        if (ImGui::Button("FLY THIS BUILD", ImVec2(-FLT_MIN, 0))) { *fly = k;  fly_now = true; }
        ImGui::EndDisabled();
        if (!can) for (auto& n : u.notes) { ImGui::PushStyleColor(ImGuiCol_Text, red);  ImGui::TextWrapped("%s", n.c_str());  ImGui::PopStyleColor(); }
        else for (auto& n : u.notes) { ImGui::PushTextWrapPos(0);  ImGui::TextDisabled("%s", n.c_str());  ImGui::PopTextWrapPos(); }
        ImGui::BeginChild("##byour", ImVec2(0, std::max(120.0f * s, DS.y - ImGui::GetCursorScreenPos().y - 40 * s)), false);
        ImGui::PushFont(fonts().mono, ImGui::GetStyle().FontSizeBase);
        if (o.ok) {
            ImGui::TextColored(C.cyan, "mass          %.0f g", o.mass_g);
            if (o.thrust_max_n > 0) ImGui::TextColored(C.cyan, "max thrust    %.1f N (4 motors)", o.thrust_max_n);
            if (o.hover_power_w > 0) ImGui::TextColored(C.cyan, "hover power   %.0f W", o.hover_power_w);
            if (o.max_current_a > 0) ImGui::TextColored(C.cyan, "full current  %.0f A%s", o.max_current_a, o.battery_limit_a > 0 ? (" (pack " + std::to_string((int)o.battery_limit_a) + " A)").c_str() : "");
            if (o.arm_stress_mpa > 0) ImGui::TextColored(C.cyan, "arm stress    %.1f MPa", o.arm_stress_mpa);
            if (o.arm_deflection_mm > 0) ImGui::TextColored(C.cyan, "arm bends     %.2f mm at full thrust", o.arm_deflection_mm);
            if (o.arm_safety > 0) ImGui::TextColored(o.arm_safety >= 3 ? C.green : red, "arm safety    %.1f  (want 3 or more)", o.arm_safety);
            if (o.arm_mass_g > 0) ImGui::TextColored(C.cyan, "4 arms weigh  %.0f g", o.arm_mass_g);
        }
        ImGui::PopFont();
        {   // the propeller (piece 62b): how fast the tips move at full throttle, and which prop the motor's test numbers belong to
            const int pri = u.props.find(u.prop_id);
            const parts::Motor* bm = u.lib.db.motor(in.motor_id);
            if (pri >= 0 && can) {
                const parts::Propeller pr = u.props.at((size_t)pri);
                ImGui::PushFont(fonts().mono, ImGui::GetStyle().FontSizeBase);
                ImGui::TextColored(C.cyan, "tip speed     %.0f m/s at %.0f rpm", parts::tip_speed_mps(pr.diameter_in, k.max_rpm), k.max_rpm);
                ImGui::PopFont();
                for (auto& w : parts::prop_warnings(pr, k.max_rpm)) ImGui::TextColored(red, "- %s", w.c_str());
            }
            if (bm && !bm->prop.empty()) {
                ImGui::PushTextWrapPos(0);
                ImGui::TextDisabled("The motor's thrust and power numbers were measured with: %s%s", bm->prop.c_str(), pri >= 0 ? ". Your pick changes the mass and the tip speed only." : ".");
                ImGui::PopTextWrapPos();
            }
        }
        if (!o.missing.empty()) {
            ImGui::Spacing();
            heading("NOT KNOWN YET");
            ImGui::Separator();
            for (auto& m : o.missing) ImGui::TextColored(C.amber, "- %s", m.c_str());
        }
        if (!o.warnings.empty()) {
            ImGui::Spacing();
            heading("WARNINGS");
            ImGui::Separator();
            for (auto& w : o.warnings) ImGui::TextColored(red, "- %s", w.c_str());
        }
        if (in.payload_mass_g > 0 && o.ok && o.thrust_max_n > 0) {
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
        ImGui::Separator();
        ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::InputText("##bname", u.name, sizeof u.name);
        ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::InputTextWithHint("##bnote", "a note: what is it for?", u.note, sizeof u.note);
        if (ImGui::Button("Save this build")) {
            u.bf.name = u.name;  u.bf.note = u.note;
            std::string err;
            if (parts::build_save(u.builds_dir, u.bf, &err)) { u.msg = "saved as " + parts::build_file_name(u.bf.name);  build_reload(u); }
            else u.msg = err;
        }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::BeginCombo("##load", u.saved.empty() ? "(no saved builds yet)" : "Load a saved build")) {
            for (const std::string& f : u.saved)
                if (ImGui::Selectable(f.c_str())) {
                    parts::BuildFile nb;  std::string err;
                    if (parts::build_load(u.builds_dir + "/" + f, &nb, &err)) {
                        u.bf = nb;  std::snprintf(u.name, sizeof u.name, "%s", nb.name.c_str());  std::snprintf(u.note, sizeof u.note, "%s", nb.note.c_str());  u.msg = "loaded " + f;
                    } else u.msg = err;
                }
            ImGui::EndCombo();
        }
        if (!u.msg.empty()) ImGui::TextColored(C.green, "%s", u.msg.c_str());
        ImGui::TextDisabled("builds: %s", u.builds_dir.c_str());
        ImGui::EndChild();
    }
    ImGui::End();
    return fly_now;
}

}  // namespace gui
