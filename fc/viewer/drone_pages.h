// drone_pages.h: the SELECT and DESIGN tabs of the VEHICLE page (piece 51).
//   SELECT  a list of drones (yours, three built-in examples, and every config/drones/*.drone file) with a plan view; "FLY THIS" loads one.
//   DESIGN  the numbers that make a drone (frame, motor, battery) with a live plan view, thrust / weight, flight time, and a Save button.
// The numbers are the same VehicleKnobs the NUMBERS tab edits, so every change goes through the same apply_vehicle() and restart.
#pragma once
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "drones.h"
#include "vehicle_panel.h"
#include "pages.h"

namespace gui {

struct DroneUi {
    std::vector<DroneInfo> list;                 // yours first, then the built-in ones, then the files
    std::string folder, msg, problems;           // where the .drone files live, the last message, files that could not be read
    char name[48] = "My drone", note[96] = "";   // what the DESIGN tab will save under
    int hover = -1;                              // the drone the mouse is over in the list (the plan view shows it)
};

inline bool same_knobs(const VehicleKnobs& a, const VehicleKnobs& b) {
    auto eq = [](double x, double y) { return std::fabs(x - y) <= 1e-9 * std::max(1.0, std::fabs(x)); };
    return eq(a.arm_m, b.arm_m) && eq(a.mass_kg, b.mass_kg) && eq(a.max_rpm, b.max_rpm) && eq(a.max_thrust_n, b.max_thrust_n) &&
           eq(a.drag_body_cda, b.drag_body_cda) && eq(a.drag_rotor, b.drag_rotor) && eq(a.drag_rot, b.drag_rot) && eq(a.batt_cells, b.batt_cells) &&
           eq(a.batt_capacity_ah, b.batt_capacity_ah) && eq(a.batt_resistance_ohm, b.batt_resistance_ohm) && eq(a.batt_watts_per_newton, b.batt_watts_per_newton);
}

inline void drones_reload(DroneUi& u, const VehicleKnobs& file_knobs) {
    u.list.clear();
    DroneInfo mine;
    mine.name = "Your drone (vehicle.cfg)";  mine.note = "the frame and motors of your own files, as the viewer started";  mine.k = file_knobs;
    u.list.push_back(mine);
    for (const DroneInfo& d : drone_presets()) u.list.push_back(d);
    u.problems.clear();
    for (const DroneInfo& d : drones_in_folder(u.folder, &u.problems)) u.list.push_back(d);
}

// The drone seen from above, drawn to scale (the same scale for every drone, so a racer looks small next to a camera drone).
inline void drone_plan(const VehicleKnobs& k, double prop_inch, float w, float h) {
    const float s = fonts().scale;
    ImGui::Dummy(ImVec2(w, h));
    const ImVec2 p0 = ImGui::GetItemRectMin(), p1 = ImGui::GetItemRectMax(), c((p0.x + p1.x) * 0.5f, (p0.y + p1.y) * 0.5f);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const Colours& C = col();
    auto U = [&](ImVec4 v, float a) { v.w = a;  return ImGui::ColorConvertFloat4ToU32(v); };
    dl->AddRectFilled(p0, p1, U(ImVec4(0.0f, 0.02f, 0.03f, 1), 0.55f));
    dl->AddRect(p0, p1, U(C.cyan, 0.25f));
    dl->AddLine(ImVec2(p0.x, c.y), ImVec2(p1.x, c.y), U(C.cyan, 0.10f));
    dl->AddLine(ImVec2(c.x, p0.y), ImVec2(c.x, p1.y), U(C.cyan, 0.10f));
    const float pxm = 0.46f * std::min(w, h) / 0.60f;                          // pixels per metre: 0.6 m from the centre just fits
    const float arm = (float)k.arm_m * pxm, a = arm / 1.41421356f;
    const float rotor = prop_inch > 0 ? (float)(prop_inch * 0.0127) * pxm : 0.56f * arm;      // a propeller radius: from its size, or nearly touching its neighbours
    const ImVec2 m[4] = {ImVec2(c.x + a, c.y - a), ImVec2(c.x - a, c.y + a), ImVec2(c.x - a, c.y - a), ImVec2(c.x + a, c.y + a)};   // motors 0..3: front right, rear left, front left, rear right
    const int spin[4] = {1, 1, -1, -1};
    for (int i = 0; i < 4; ++i) dl->AddLine(c, m[i], U(C.text, 0.8f), 3 * s);
    const float body = std::max(7 * s, 0.30f * arm);
    dl->AddRectFilled(ImVec2(c.x - body, c.y - body), ImVec2(c.x + body, c.y + body), U(C.cyan_dim, 0.9f), 3 * s);
    dl->AddTriangleFilled(ImVec2(c.x, c.y - body - 9 * s), ImVec2(c.x - 6 * s, c.y - body - 1 * s), ImVec2(c.x + 6 * s, c.y - body - 1 * s), U(C.amber, 1));      // the front
    for (int i = 0; i < 4; ++i) {
        const ImVec4 tint = spin[i] > 0 ? C.cyan : C.amber;
        dl->AddCircleFilled(m[i], rotor, U(tint, 0.10f), 40);
        dl->AddCircle(m[i], rotor, U(tint, 0.85f), 40, 1.5f * s);
        dl->AddCircleFilled(m[i], 3 * s, U(tint, 1), 8);
        const char* t = spin[i] > 0 ? "CCW" : "CW";
        const ImVec2 sz = fonts().mono->CalcTextSizeA(11 * s, 1e9f, 0, t);
        dl->AddText(fonts().mono, 11 * s, ImVec2(m[i].x - sz.x * 0.5f, m[i].y + 6 * s), U(tint, 0.9f), t);
    }
    const float bar = 0.10f * pxm;                                              // a scale bar: 10 cm
    dl->AddLine(ImVec2(p0.x + 12 * s, p1.y - 14 * s), ImVec2(p0.x + 12 * s + bar, p1.y - 14 * s), U(C.text, 0.9f), 2 * s);
    dl->AddText(fonts().mono, 11 * s, ImVec2(p0.x + 12 * s + bar + 6 * s, p1.y - 21 * s), U(C.text, 0.9f), "10 cm");
    char t[64];
    std::snprintf(t, sizeof t, "wheelbase %.0f mm", 2000 * k.arm_m);
    const ImVec2 sz = fonts().mono->CalcTextSizeA(12 * s, 1e9f, 0, t);
    dl->AddText(fonts().mono, 12 * s, ImVec2(p1.x - sz.x - 12 * s, p1.y - 21 * s), U(C.cyan_dim, 1), t);
}

// the four big numbers every drone is judged by
inline void drone_cards(const VehicleKnobs& k) {
    const double tw = drone_thrust_weight(k), mins = drone_hover_minutes(k);
    const ImVec4 green(0.24f, 0.86f, 0.59f, 1), red(1.0f, 0.42f, 0.42f, 1), white(0.90f, 0.92f, 0.94f, 1);
    char a[32], b[32], c[32];
    std::snprintf(a, sizeof a, "%.2f", tw);
    std::snprintf(b, sizeof b, "%.0f %%", drone_hover_percent(k));
    if (mins > 0) std::snprintf(c, sizeof c, "%.0f min", mins);  else std::snprintf(c, sizeof c, "no pack");
    card("thrust / weight", a, tw >= 1.5 ? green : red);
    ImGui::SameLine(0, 28 * fonts().scale);
    card("hover throttle", b, white);
    ImGui::SameLine(0, 28 * fonts().scale);
    card("hover time (rough)", c, white);
    if (tw < 1) ImGui::TextColored(red, "Cannot lift off");
    else if (tw < 1.5) ImGui::TextColored(red, "Barely lifts off: no room to manoeuvre");
}

// The SELECT tab. Returns the index of the drone to fly when "FLY THIS" is pressed, otherwise -1.
inline int drone_select_panel(DroneUi& u, const VehicleKnobs& now) {
    const ImVec2 DS = ImGui::GetIO().DisplaySize;
    const float s = fonts().scale;
    int pick = -1;
    u.hover = -1;
    if (panel_begin("SELECT A DRONE", ImVec2(24, top_margin()), ImVec2(0, 0), 540)) {
        int cur = -1;
        for (int i = 0; i < (int)u.list.size(); ++i) if (same_knobs(u.list[i].k, now)) cur = i;
        ImGui::TextColored(cur >= 0 ? col().green : col().amber, "Flying now: %s", cur >= 0 ? u.list[cur].name.c_str() : "an edited drone (see the DESIGN tab)");
        ImGui::Separator();
        ImGui::BeginChild("##droneList", ImVec2(0, std::min(DS.y * 0.58f, (float)u.list.size() * 112 * s + 8)), false);
        for (int i = 0; i < (int)u.list.size(); ++i) {
            const DroneInfo& d = u.list[i];
            ImGui::PushID(i);
            ImGui::BeginGroup();
            const float right = ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x, bw = 110 * s;
            heading(d.name.c_str());
            if (d.from_file) { ImGui::SameLine();  ImGui::TextDisabled("(file)"); }
            ImGui::SameLine(right - bw);
            ImGui::BeginDisabled(i == cur);
            if (ImGui::Button(i == cur ? "FLYING" : "FLY THIS", ImVec2(bw, 0))) pick = i;
            ImGui::EndDisabled();
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.55f, 0.58f, 0.63f, 1));
            ImGui::TextWrapped("%s", d.note.c_str());
            ImGui::PopStyleColor();
            ImGui::PushFont(fonts().mono, ImGui::GetStyle().FontSizeBase);
            const double mins = drone_hover_minutes(d.k);
            ImGui::TextColored(col().cyan, "arm %.0f mm   %.2f kg   T/W %.1f   hover %.0f %%   %s", 1000 * d.k.arm_m, d.k.mass_kg, drone_thrust_weight(d.k), drone_hover_percent(d.k),
                               mins > 0 ? (std::to_string((int)std::lround(mins)) + " min").c_str() : "no pack");
            ImGui::PopFont();
            ImGui::EndGroup();
            if (ImGui::IsItemHovered()) u.hover = i;
            ImGui::Separator();
            ImGui::PopID();
        }
        ImGui::EndChild();
        if (ImGui::Button("Read the drones folder again")) { drones_reload(u, u.list.empty() ? now : u.list[0].k);  u.msg = "folder read"; }
        ImGui::SameLine();
        ImGui::TextDisabled("%s", u.folder.c_str());
        if (!u.problems.empty()) ImGui::TextColored(ImVec4(1.0f, 0.42f, 0.42f, 1), "%s", u.problems.c_str());
        ImGui::TextDisabled("A new drone restarts the flight. Nothing here changes your config files.");
    }
    ImGui::End();
    const int show = u.hover >= 0 ? u.hover : 0;
    if (!u.list.empty() && panel_begin("PLAN VIEW", ImVec2(DS.x - 24, top_margin()), ImVec2(1, 0), 380)) {
        const DroneInfo& d = u.list[std::min(show, (int)u.list.size() - 1)];
        heading(d.name.c_str());
        ImGui::Separator();
        drone_plan(d.k, d.prop_inch, 360 * s, 300 * s);
        ImGui::Spacing();
        drone_cards(d.k);
        ImGui::TextDisabled("%s", u.hover >= 0 ? "under the mouse" : "move the mouse over a drone");
    }
    if (!u.list.empty()) ImGui::End();
    return pick;
}

// The DESIGN tab: sliders for the frame, the motor and the battery on the left, the drone drawn from above with its numbers and a Save button on the right.
// Returns what moved, in the same form as the NUMBERS tab (the viewer rebuilds the simulator numbers and restarts when a slider is let go).
inline Event drone_design_panel(DroneUi& u, VehicleKnobs& k, const VehicleKnobs& file) {
    Event ev;
    const ImVec2 DS = ImGui::GetIO().DisplaySize;
    const float s = fonts().scale;
    if (panel_begin("DESIGN", ImVec2(24, top_margin()), ImVec2(0, 0), 420)) {
        heading("FRAME");
        ImGui::Separator();
        knob(ev, "Arm length (centre to a motor)", &k.arm_m, file.arm_m, 0.05, 0.80, "%.3f m");
        knob(ev, "Weight (with battery and camera)", &k.mass_kg, file.mass_kg, 0.2, 12.0, "%.2f kg");
        ImGui::Spacing();
        heading("MOTOR AND PROPELLER");
        ImGui::Separator();
        knob(ev, "Max rpm", &k.max_rpm, file.max_rpm, 2000, 45000, "%.0f rpm");
        knob(ev, "Max thrust of ONE motor", &k.max_thrust_n, file.max_thrust_n, 1.0, 60.0, "%.1f N");
        ImGui::TextDisabled("A faster fan on the same propeller pushes with rpm squared.");
        ImGui::Spacing();
        heading("BATTERY");
        ImGui::Separator();
        knob(ev, "Cells in series (0 = no pack)", &k.batt_cells, file.batt_cells, 0, 12, "%.0f S");
        if (k.batt_cells > 0) {
            knob(ev, "Capacity", &k.batt_capacity_ah, file.batt_capacity_ah, 0.3, 30, "%.1f Ah");
            knob(ev, "Pack resistance", &k.batt_resistance_ohm, file.batt_resistance_ohm, 0.0, 0.2, "%.3f ohm");
            knob(ev, "Watts per newton of thrust", &k.batt_watts_per_newton, file.batt_watts_per_newton, 3, 40, "%.0f W/N");
        } else {
            ImGui::TextDisabled("no pack: endless power, one hover throttle for ever");
        }
        ImGui::Spacing();
        if (ImGui::Button("Back to your files' drone")) ev.reset = true;
        ImGui::TextWrapped("Drag and the weather are on the NUMBERS tab. An amber name means: different from your file.");
    }
    ImGui::End();
    if (panel_begin("YOUR DRONE", ImVec2(DS.x - 24, top_margin()), ImVec2(1, 0), 400)) {
        heading("PLAN VIEW");
        ImGui::Separator();
        drone_plan(k, 0, 380 * s, 270 * s);
        ImGui::Spacing();
        drone_cards(k);
        ImGui::Spacing();
        heading("SAVE AS A DRONE FILE");
        ImGui::Separator();
        ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::InputText("##dname", u.name, sizeof u.name);
        ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::InputTextWithHint("##dnote", "a note: what is it for?", u.note, sizeof u.note);
        if (ImGui::Button("Save it")) {
            DroneInfo d;
            d.name = u.name;  d.note = u.note;  d.k = k;
            std::string err;
            if (d.name.empty()) u.msg = "give it a name first";
            else if (drone_save(u.folder, d, &err)) { u.msg = "saved as " + drone_file_name(d.name) + ", it is in the SELECT list now";  drones_reload(u, file); }
            else u.msg = err;
        }
        if (!u.msg.empty()) { ImGui::SameLine();  ImGui::TextColored(col().green, "%s", u.msg.c_str()); }
        ImGui::TextDisabled("into %s", u.folder.c_str());
    }
    ImGui::End();
    return ev;
}

}  // namespace gui
