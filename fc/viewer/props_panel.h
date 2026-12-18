// props_panel.h: the Objects window (piece 49): add, select, move, resize and delete the movable props; drive the rover; save and load them.
// Distances to the selected prop are shown from the drone, so the window doubles as a ruler.
#pragma once
#include <cmath>
#include <string>
#include <vector>
#include "gui.h"
#include "props.h"

namespace gui {

struct PropsUi {
    int sel = -1;                    // the selected prop, -1 = none
    float drive = 0, turn = 0;       // the hold-down buttons of the window, -1..1 (the numpad is added by the viewer)
    std::string message;             // the last thing the Save / Load buttons did
};

inline void props_panel(std::vector<Prop>& ps, PropsUi& ui, Vec3 drone, const std::string& path, bool docked = false) {
    const ImGuiIO& io = ImGui::GetIO();
    if (!docked) ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - 16, io.DisplaySize.y - 52), ImGuiCond_FirstUseEver, ImVec2(1, 1));
    if (!docked) ImGui::SetNextWindowSize(ImVec2(340, 0), ImGuiCond_FirstUseEver);
    if (!docked) ImGui::SetNextWindowCollapsed(true, ImGuiCond_FirstUseEver);
    if (docked) panel_begin("OBJECTS", ImVec2(24, top_margin()), ImVec2(0, 0), 440);
    else ImGui::Begin("Objects", nullptr, ImGuiWindowFlags_NoResize);
    ui.drive = ui.turn = 0;
    auto add = [&](PropKind k, const char* name) {
        Prop p;  p.kind = k;
        if (k == PropKind::Box)  { p.a = 1.0;  p.b = 1.0;  p.h = 1.0; }
        if (k == PropKind::Cyl)  { p.a = 0.5;  p.h = 1.0; }
        if (k == PropKind::Pole) { p.a = 0.05; p.h = 5.0;  p.solid = false; }
        if (k == PropKind::Pad)  { p.a = 1.0;  p.h = 0.1;  p.solid = false; }
        p.place(std::round(drone.x + 4.0), std::round(drone.y));                      // 4 m north of the drone
        ps.push_back(p);  ui.sel = (int)ps.size() - 1;  ui.message = std::string("added a ") + name;
    };
    if (ImGui::Button("+ Cube")) add(PropKind::Box, "cube");
    ImGui::SameLine();
    if (ImGui::Button("+ Cylinder")) add(PropKind::Cyl, "cylinder");
    ImGui::SameLine();
    if (ImGui::Button("+ Pole 5 m")) add(PropKind::Pole, "pole");
    ImGui::SameLine();
    if (ImGui::Button("+ Pad")) add(PropKind::Pad, "pad");
    if (ImGui::Button("+ Rover (drive it)")) {
        add(PropKind::Cyl, "rover");
        Prop& r = ps.back();  r.a = 0.6;  r.h = 0.35;  r.motion = PropMotion::Driven;  r.speed_max = 3;
    }
    ImGui::SameLine();
    if (ImGui::Button("Clear all")) { ps.clear();  ui.sel = -1;  ui.message = "cleared"; }
    if (ui.sel >= (int)ps.size()) ui.sel = ps.empty() ? -1 : (int)ps.size() - 1;
    ImGui::Separator();
    if (ps.empty()) ImGui::TextDisabled("no objects yet. Press a + button: it appears 4 m north of the drone.");
    for (size_t i = 0; i < ps.size(); ++i) {
        char label[96];
        std::snprintf(label, sizeof label, "#%zu  %s  %s%s", i + 1, prop_kind_name(ps[i].kind), prop_motion_name(ps[i].motion), ps[i].solid ? "" : "  (picture)");
        if (ImGui::Selectable(label, ui.sel == (int)i)) ui.sel = (int)i;
    }
    if (ui.sel >= 0) {
        Prop& p = ps[ui.sel];
        ImGui::Separator();
        auto num = [&](const char* name, double& v, float lo, float hi, const char* fmt) { float f = (float)v;  ImGui::SetNextItemWidth(-90);  if (ImGui::SliderFloat(name, &f, lo, hi, fmt)) v = f; };
        double cn = p.cn, ce = p.ce;
        num("north", cn, -80, 80, "%.1f m");  num("east", ce, -80, 80, "%.1f m");
        if (cn != p.cn || ce != p.ce) { p.cn = cn;  p.ce = ce;  p.n = cn;  p.e = ce; }
        if (p.kind == PropKind::Box) { num("size north", p.a, 0.2f, 20, "%.1f m");  num("size east", p.b, 0.2f, 20, "%.1f m");  num("height", p.h, 0.1f, 30, "%.1f m"); }
        else if (p.kind == PropKind::Pad) { num("radius", p.a, 0.3f, 6, "%.1f m"); }
        else { num("radius", p.a, 0.02f, 3, "%.2f m");  num("height", p.h, 0.1f, 30, "%.1f m"); }
        if (p.kind != PropKind::Pad) ImGui::Checkbox("solid (the drone can hit it)", &p.solid);
        int m = (int)p.motion;
        const char* names[] = {"still", "driven by you", "circle", "back and forth"};
        ImGui::SetNextItemWidth(-90);
        if (ImGui::Combo("motion", &m, names, 4)) { p.motion = (PropMotion)m;  p.phase = 0;  p.speed = 0;  p.cn = p.n;  p.ce = p.e; }
        if (p.motion == PropMotion::Circle) { num("radius of lap", p.reach, 0.5f, 40, "%.1f m");  num("seconds per lap", p.period, 4, 120, "%.0f s"); }
        if (p.motion == PropMotion::Line)   { num("half length", p.reach, 0.5f, 40, "%.1f m");  num("seconds per swing", p.period, 4, 120, "%.0f s");
                                              float deg = (float)(p.dir * 57.29577951308232);  ImGui::SetNextItemWidth(-90);  if (ImGui::SliderFloat("direction", &deg, 0, 359, "%.0f deg (0 = north)")) p.dir = deg / 57.29577951308232; }
        if (p.motion == PropMotion::Driven) {
            num("top speed", p.speed_max, 0.5f, 8, "%.1f m/s");
            ImGui::TextDisabled("numpad 8 / 5 forward and back, 4 / 6 turn, or hold:");
            ImGui::Button("  ^ fwd  ");
            if (ImGui::IsItemActive()) ui.drive += 1;
            ImGui::SameLine();
            ImGui::Button("  v back  ");
            if (ImGui::IsItemActive()) ui.drive -= 1;
            ImGui::SameLine();
            ImGui::Button(" < left ");
            if (ImGui::IsItemActive()) ui.turn -= 1;
            ImGui::SameLine();
            ImGui::Button(" right > ");
            if (ImGui::IsItemActive()) ui.turn += 1;
            ImGui::Text("heading %.0f deg   speed %.1f m/s", std::fmod(std::fmod(p.dir * 57.29577951308232, 360.0) + 360.0, 360.0), p.speed);
        }
        const double dn = p.n - drone.x, de = p.e - drone.y, flat = std::hypot(dn, de);
        const double gap = (p.kind == PropKind::Pad ? 0.0 : p.h * 0.5) - (-drone.z);           // height of the object's middle minus the height of the drone
        ImGui::Text("from the drone: %.1f m away (%.1f m north, %.1f m east); its middle is %.1f m %s the drone", std::sqrt(flat * flat + gap * gap), dn, de, std::fabs(gap), gap > 0 ? "above" : "below");
        if (ImGui::Button("Delete")) { ps.erase(ps.begin() + ui.sel);  ui.sel = -1;  ui.message = "deleted"; }
        else {
            ImGui::SameLine();
            if (ImGui::Button("Copy")) { Prop q = p;  q.place(p.cn + 2, p.ce + 2);  ps.push_back(q);  ui.sel = (int)ps.size() - 1; }
            ImGui::SameLine();
            if (ImGui::Button("Bring under drone")) { p.place(std::round(drone.x), std::round(drone.y));  p.motion = PropMotion::Still; }
        }
    }
    ImGui::Separator();
    if (ImGui::Button("Save")) ui.message = props_save(path, ps) ? "saved to " + path : "could not write " + path;
    ImGui::SameLine();
    if (ImGui::Button("Load")) {
        try { std::vector<Prop> loaded;  ui.message = props_load(path, &loaded) ? (ps = loaded, ui.sel = -1, "loaded " + path) : "no file " + path; }
        catch (const std::exception& e) { ui.message = e.what(); }
    }
    ImGui::SameLine();  ImGui::TextDisabled("%s", ui.message.c_str());
    ImGui::End();
}

}  // namespace gui
