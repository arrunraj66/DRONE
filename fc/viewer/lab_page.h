// lab_page.h: the LAB tab of the VEHICLE page (piece L3). Choose the arm's material, shape and size and see its weight, bending, safety and
// shaking, side by side for every material. The motor, propeller and battery are the ones picked in the BUILD tab. The 3D drone follows.
#pragma once
#include <cmath>
#include <vector>
#include "implot.h"
#include "vibration.h"
#include "arm_lab.h"
#include "build_page.h"
#include "drone_hd.h"

namespace gui {

struct LabUi {
    lab::Arm arm;
    std::string material = "carbon_laminate", msg;
    double plate_mm = 2, rest_g = 250;
    bool show = true;                       // draw these parts on the 3D drone
    int view = 0;                           // left panel: 0 = the frame, 1 = vibration
    bool shake = false;                     // out-of-balance motors, felt by the simulated IMU
    float unbalance_gmm = 2;
    double arm_hz = -1;                     // worked out on the panel below
    float ax[400] = {}, ay[400] = {}, az[400] = {};      // the last second of accelerometer readings
    int at = 0, have = 0;
    void record(double x, double y, double z) { ax[at] = (float)x;  ay[at] = (float)y;  az[at] = (float)z;  at = (at + 1) % 400;  if (have < 400) ++have; }
    VibParams vib() const { VibParams v;  v.unbalance_gmm = shake ? unbalance_gmm : 0;  v.arm_hz = arm_hz > 0 ? arm_hz : 0;  return v; }
    double level(const float* a) const {     // how far the readings swing about their average, m/s^2 (root mean square)
        if (have < 2) return 0;
        double m = 0, q = 0;
        for (int i = 0; i < have; ++i) m += a[i];
        m /= have;
        for (int i = 0; i < have; ++i) q += (a[i] - m) * (a[i] - m);
        return std::sqrt(q / have);
    }
};

inline lab::Material lab_material(const parts::Table& t, size_t r) { return {t.val(r, "density_kgm3"), t.val(r, "E_gpa"), t.val(r, "strength_mpa")}; }

// how the chosen parts look on the drone
inline void lab_look(const LabUi& u, const BuildUi& b) {
    hdm::Look& k = hdm::look();
    k = hdm::Look();
    if (!u.show) return;
    k.arm_shape = u.arm.shape;
    k.arm_w = (float)u.arm.outer_mm / 1000.0f;
    k.arm_h = (float)(u.arm.shape == lab::PLATE ? u.arm.wall_mm : u.arm.outer_mm) / 1000.0f;
    const std::string& id = u.material;
    auto paint = [&](float r, float g, float bl, float rough, float metal, bool weave) { k.r = r;  k.g = g;  k.b = bl;  k.rough = rough;  k.metal = metal;  k.weave = weave; };
    if (id.rfind("alumin", 0) == 0) paint(0.74f, 0.76f, 0.79f, 0.32f, 0.9f, false);
    else if (id.rfind("petg", 0) == 0) paint(0.05f, 0.45f, 0.75f, 0.30f, 0.05f, false);
    else if (id.rfind("pla", 0) == 0) paint(0.88f, 0.88f, 0.84f, 0.65f, 0.0f, false);
    else if (id.rfind("pa6", 0) == 0 || id.rfind("markforged", 0) == 0) paint(0.13f, 0.13f, 0.14f, 0.80f, 0.0f, false);
    const int p = b.props.find(b.prop_id);
    if (p >= 0) {
        const parts::Propeller x = b.props.at((size_t)p);
        if (x.diameter_in > 0) k.prop_r = (float)(x.diameter_in * 0.0254 / 2);
        if (x.blades >= 2 && x.blades <= 6) k.blades = (int)x.blades;
    }
}

inline void lab_panel(LabUi& u, BuildUi& b) {
    const ImVec2 DS = ImGui::GetIO().DisplaySize;
    const float s = fonts().scale;
    const Colours& C = col();
    const ImVec4 red(1.0f, 0.42f, 0.42f, 1);
    const parts::Table& mats = b.lib.materials;
    const int mi = mats.find(u.material);

    // the motor of the BUILD tab: its thrust, its speed, and what the whole drone weighs
    parts::BuildIn in = b.bf.in;  in.motors = 4;
    const parts::BuildOut o = b.problem.empty() ? parts::evaluate(b.lib, in) : parts::BuildOut();
    const parts::Motor* m = b.lib.db.motor(in.motor_id);
    const double force = m ? parts::max_thrust_n(b.lib.db, *m) : -1;
    double rpm_max = -1;
    if (m) {
        const parts::MotorTest* t = b.lib.db.full_throttle_test(in.motor_id);
        const int bi = b.lib.batteries.find(in.battery_id);
        if (t && parts::known(t->rpm)) rpm_max = t->rpm;
        else if (bi >= 0) rpm_max = parts::noload_rpm(*m, b.lib.batteries.val((size_t)bi, "cells") * b.lib.batteries.val((size_t)bi, "nominal_v"));
    }
    const double motor_g = (m && parts::known(m->mass_g) ? m->mass_g : 0) + in.prop_mass_g;
    const double hover_rps = (o.ok && o.thrust_to_weight > 1 && rpm_max > 0) ? rpm_max / std::sqrt(o.thrust_to_weight) / 60.0 : -1;
    double blades = 2;
    {   const int p = b.props.find(b.prop_id);  if (p >= 0 && b.props.at((size_t)p).blades >= 2) blades = b.props.at((size_t)p).blades; }
    u.arm.length_m = b.bf.in.arm_length_m;

    if (panel_begin("ARM AND FRAME", ImVec2(24, top_margin()), ImVec2(0, 0), 400)) {
        if (!b.problem.empty()) ImGui::TextWrapped("%s", b.problem.c_str());
        if (ImGui::RadioButton("Arm and frame", u.view == 0)) u.view = 0;
        ImGui::SameLine();
        if (ImGui::RadioButton("Vibration", u.view == 1)) u.view = 1;
        if (u.view == 1) {
        heading("OUT OF BALANCE");
        ImGui::Separator();
        ImGui::Checkbox("Motors out of balance (the sensors feel it)", &u.shake);
        ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::SliderFloat("##unb", &u.unbalance_gmm, 0.5f, 20.0f, "%.1f gram mm off centre");
        const double lx = u.level(u.ax), ly = u.level(u.ay), lz = u.level(u.az), worst = std::max(lx, std::max(ly, lz));
        heading("WHAT THE ACCELEROMETER FEELS");
        ImGui::Separator();
        ImGui::TextColored(worst < 30 ? C.green : worst < 60 ? C.amber : red, "shaking  x %.2f  y %.2f  z %.2f m/s2", lx, ly, lz);
        ImGui::TextDisabled("below 30 is low, above 60 is very high");
        if (u.have == 400 && ImPlot::BeginPlot("##vibplot", ImVec2(-FLT_MIN, 200 * s), ImPlotFlags_NoMouseText)) {
            ImPlot::SetupAxes("last second", "m/s2", ImPlotAxisFlags_NoTickLabels);
            static float t[400], za[400];
            double mean = 0, span = 1;                                              // never zoom in closer than 1 m/s2
            for (int i = 0; i < 400; ++i) mean += u.az[i] / 400.0;
            for (int i = 0; i < 400; ++i) { t[i] = (float)i;  za[i] = u.az[(u.at + i) % 400] - (float)mean;  span = std::max(span, 1.2 * std::fabs(za[i])); }     // oldest first
            ImPlot::SetupAxisLimits(ImAxis_X1, 0, 399, ImGuiCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, -span, span, ImGuiCond_Always);
            ImPlot::PlotLine("up-down", t, za, 400);
            ImPlot::EndPlot();
        }
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("The arm shakes by itself at %.0f Hz (from the arm chosen on 'Arm and frame'). The flight code reads these same shaken values.", u.arm_hz > 0 ? u.arm_hz : 0.0);
        ImGui::PopTextWrapPos();
        } else {
        heading("MATERIAL");
        ImGui::Separator();
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::BeginCombo("##lmat", mi >= 0 ? mats.str((size_t)mi, "name").c_str() : "(choose)")) {
            for (size_t r = 0; r < mats.rows.size(); ++r) if (ImGui::Selectable(mats.str(r, "name").c_str(), mats.rows[r][0] == u.material)) u.material = mats.rows[r][0];
            ImGui::EndCombo();
        }
        heading("SHAPE OF THE ARM");
        ImGui::Separator();
        for (int i = 0; i < 3; ++i) {
            if (i) ImGui::SameLine();
            if (ImGui::RadioButton(lab::SHAPE_NAMES[i], u.arm.shape == i) && u.arm.shape != i) { u.arm.shape = i;  u.arm.outer_mm = i == lab::PLATE ? 24 : 16;  u.arm.wall_mm = i == lab::PLATE ? 4 : 1; }
        }
        const bool plate = u.arm.shape == lab::PLATE;
        num_box(plate ? "Width" : "Outside size", &u.arm.outer_mm, 1, 6, 60, "%.1f mm");
        num_box(plate ? "Thickness" : "Wall", &u.arm.wall_mm, 0.25, 0.25, plate ? 12 : u.arm.outer_mm / 2, "%.2f mm");
        num_box("Arm length (same as in BUILD)", &b.bf.in.arm_length_m, 0.01, 0.05, 0.80, "%.3f m");
        heading("THE REST OF THE FRAME");
        ImGui::Separator();
        num_box("Thickness of the two body plates", &u.plate_mm, 0.5, 0.5, 8, "%.1f mm");
        num_box("Screws, legs, wires, flight controller", &u.rest_g, 10, 0, 3000, "%.0f g");
        ImGui::Checkbox("Show these parts on the 3D drone", &u.show);
        ImGui::PushTextWrapPos(0);  ImGui::TextDisabled("Motor, propeller and battery come from the BUILD tab. The frame mass here is a rough estimate.");  ImGui::PopTextWrapPos();
        }
    }
    ImGui::End();

    if (panel_begin("WHAT IT DOES", ImVec2(DS.x - 24, top_margin()), ImVec2(1, 0), 500)) {
        const lab::Material mat = mi >= 0 ? lab_material(mats, (size_t)mi) : lab::Material();
        const lab::Result r = lab::arm(u.arm, mat, force > 0 ? force : 0, motor_g);
        u.arm_hz = r.natural_hz;
        const double fm = lab::frame_mass_g(u.arm, mat, u.plate_mm, u.rest_g);
        if (force <= 0) ImGui::TextColored(C.amber, "Pick a motor with a known thrust in the BUILD tab.");
        ImGui::PushFont(fonts().mono, ImGui::GetStyle().FontSizeBase);
        auto line = [&](const char* name, double v, const char* fmt) { if (v >= 0) ImGui::TextColored(C.cyan, fmt, name, v);  else ImGui::TextColored(C.amber, "%-16s not known", name); };
        line("one arm", r.mass_g, "%-16s %.0f g");
        line("frame (rough)", fm, "%-16s %.0f g");
        if (force > 0) {
            line("bends", r.bend_mm, "%-16s %.2f mm at full thrust");
            line("safety", r.safety, "%-16s %.1f  (want 3 or more)");
        }
        line("arm shakes at", r.natural_hz, "%-16s %.0f Hz");
        if (hover_rps > 0) ImGui::TextColored(C.cyan, "%-16s %.0f turns a second", "motor at hover", hover_rps);
        ImGui::PopFont();
        const lab::Shake sh = lab::shake(r.natural_hz, hover_rps, blades);
        ImGui::PushTextWrapPos(0);
        if (sh == lab::AT_HOVER) ImGui::TextColored(red, "The arm will shake at hover: the motor beats close to the arm's own rhythm. Make it stiffer or shorter.");
        if (sh == lab::BELOW_HOVER) ImGui::TextColored(C.amber, "Floppy arm: the motors pass its rhythm on the way up to hover. Stiffer is better.");
        if (sh == lab::FINE) ImGui::TextColored(C.green, "The arm is stiffer than the motor's beat at hover.");
        if (force > 0 && r.safety > 0 && r.safety < 3) ImGui::TextColored(red, "Too little margin: a hard landing is far stronger than full thrust.");
        ImGui::PopTextWrapPos();
        ImGui::BeginDisabled(fm < 0);
        if (ImGui::Button("Use this frame in my build", ImVec2(-FLT_MIN, 0))) {
            b.bf.in.frame_mass_g = std::round(fm);  b.bf.in.material_id = u.material;
            if (u.arm.shape == lab::ROUND) { b.bf.in.tube_od_mm = u.arm.outer_mm;  b.bf.in.tube_id_mm = u.arm.outer_mm - 2 * u.arm.wall_mm;  u.msg = "BUILD now has this frame mass, material and tube"; }
            else u.msg = "BUILD now has this frame mass and material (its own arm check is for round tubes)";
        }
        ImGui::EndDisabled();
        if (!u.msg.empty()) { ImGui::PushTextWrapPos(0);  ImGui::TextColored(C.green, "%s", u.msg.c_str());  ImGui::PopTextWrapPos(); }
        ImGui::Spacing();
        heading("EVERY MATERIAL, SAME SHAPE");
        ImGui::Separator();
        if (ImGui::BeginTable("##cmp", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollY, ImVec2(0, std::max(100.0f * s, DS.y - ImGui::GetCursorScreenPos().y - 40 * s)))) {
            ImGui::TableSetupColumn("material", ImGuiTableColumnFlags_WidthStretch, 4.2f);
            for (const char* h : {"arm g", "bend", "safety", "Hz"}) ImGui::TableSetupColumn(h, ImGuiTableColumnFlags_WidthStretch, 1.0f);
            ImGui::TableHeadersRow();
            for (size_t i = 0; i < mats.rows.size(); ++i) {
                const lab::Result x = lab::arm(u.arm, lab_material(mats, i), force > 0 ? force : 0, motor_g);
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                if (ImGui::Selectable(mats.str(i, "name").c_str(), mats.rows[i][0] == u.material, ImGuiSelectableFlags_SpanAllColumns)) u.material = mats.rows[i][0];
                auto cell = [&](double v, const char* fmt) { ImGui::TableNextColumn();  if (v >= 0) ImGui::Text(fmt, v);  else ImGui::TextDisabled("?"); };
                cell(x.mass_g, "%.0f");  cell(force > 0 ? x.bend_mm : -1, "%.2f");  cell(x.safety, "%.1f");  cell(x.natural_hz, "%.0f");
            }
            ImGui::EndTable();
        }
    }
    ImGui::End();
}

}  // namespace gui
