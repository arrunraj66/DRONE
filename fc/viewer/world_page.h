// world_page.h: the EDITOR tab of the WORLD page (piece 54). A top-down map of the world: pick a thing to add, click the ground to put it there,
// click a thing to select it, drag it to move it, change its size in the panel, Delete removes it, Save writes world.cfg.
// The map is the real 3D view with the camera straight above (pitch -90, north at the top of the screen). The logic is in world_edit.h and camray.h.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include "camray.h"
#include "gui.h"
#include "world_edit.h"

namespace gui {

struct WorldEditUi {
    WKind tool = WKind::None;                   // None: click selects and drags; otherwise the next click on the ground places this kind
    WHit sel;                                   // the selected thing (kind and place in its list)
    int snap = 1;                               // 0 off, 1 = 0.5 m, 2 = 1 m, 3 = 2 m
    double n = 0, e = 0, height = 60;           // where the camera is: over (north, east), this many metres up
    double aspect = 1.6;                        // window width / height of the last frame (the viewer sets it)
    bool hover_ok = false;  double hover_n = 0, hover_e = 0;       // the ground point under the mouse
    bool dragging = false, panning = false, moving = false;  double grab_n = 0, grab_e = 0;  float press_x = 0, press_y = 0;
    bool unsaved = false;
    std::string message;
};

inline double edit_snap_step(const WorldEditUi& u) { static const double st[4] = {0, 0.5, 1, 2};  return st[u.snap & 3]; }

// Put the camera above the map. C is the viewer's Camera (x, y, z, yaw, pitch); GL axes: x east, y up, z = -north.
template <class C> inline void world_editor_camera(WorldEditUi& u, C& cam, double aspect) {
    u.aspect = aspect;
    cam.x = (float)u.e;  cam.y = (float)u.height;  cam.z = (float)(-u.n);  cam.yaw = 0;  cam.pitch = -90;
}

// Mouse: left click places or selects, left drag moves, right drag pans the map, the wheel zooms, Delete removes, Esc lets go.
inline void world_editor_mouse(WorldEditUi& u, World& w, bool live) {
    ImGuiIO& io = ImGui::GetIO();
    ImVec2 mp = io.MousePos;
    auto ground = [&](ImVec2 p, double* n, double* e) {
        if (io.DisplaySize.x < 1 || io.DisplaySize.y < 1) return false;
        return ground_point(u.e, u.height, -u.n, 0, -90, 60, u.aspect, 2.0 * p.x / io.DisplaySize.x - 1, 1.0 - 2.0 * p.y / io.DisplaySize.y, n, e);
    };
    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) u.dragging = u.moving = false;
    if (!ImGui::IsMouseDown(ImGuiMouseButton_Right)) u.panning = false;
    u.hover_ok = false;
    if (!live) { u.dragging = u.panning = u.moving = false;  return; }
    const bool over_ui = io.WantCaptureMouse && !u.dragging && !u.panning;
    const bool mouse_ok = ImGui::IsMousePosValid(&mp);
    if (mouse_ok && !over_ui) u.hover_ok = ground(mp, &u.hover_n, &u.hover_e);
    const double step = edit_snap_step(u);

    if (mouse_ok && !over_ui && io.MouseWheel != 0) u.height = std::min(160.0, std::max(6.0, u.height * std::exp(-0.12 * io.MouseWheel)));
    if (mouse_ok && !over_ui && ImGui::IsMouseClicked(ImGuiMouseButton_Right)) u.panning = true;
    if (u.panning && mouse_ok) {                                     // the ground under the mouse stays under the mouse
        double n0, e0, n1, e1;
        if (ground(ImVec2(mp.x - io.MouseDelta.x, mp.y - io.MouseDelta.y), &n0, &e0) && ground(mp, &n1, &e1)) { u.n += n0 - n1;  u.e += e0 - e1; }
    }
    if (mouse_ok && u.hover_ok && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        if (u.tool != WKind::None) {                                 // place
            const WHit h = world_add(w, u.tool, snap_to(u.hover_n, step), snap_to(u.hover_e, step));
            u.sel = h;  u.tool = WKind::None;  u.unsaved = true;
            u.message = std::string("added a ") + wkind_name(h.kind);
        } else {                                                     // select, and get ready to drag
            u.sel = world_pick(w, u.hover_n, u.hover_e);
            WProps p;
            if (u.sel.ok() && world_get(w, u.sel, &p)) { u.dragging = true;  u.moving = false;  u.grab_n = p.n - u.hover_n;  u.grab_e = p.e - u.hover_e;  u.press_x = mp.x;  u.press_y = mp.y; }
        }
    }
    if (u.dragging && mouse_ok && u.sel.ok()) {                       // a click is not a drag: the thing only moves after the mouse went 4 pixels
        if (std::fabs(mp.x - u.press_x) + std::fabs(mp.y - u.press_y) > 4.0f * fonts().scale) u.moving = true;
        double gn, ge;
        if (u.moving && ground(mp, &gn, &ge)) { world_move(w, u.sel, snap_to(gn + u.grab_n, step), snap_to(ge + u.grab_e, step));  u.unsaved = true; }
    }
    if (!io.WantTextInput) {
        if (u.sel.ok() && (ImGui::IsKeyPressed(ImGuiKey_Delete) || ImGui::IsKeyPressed(ImGuiKey_Backspace))) {
            u.message = std::string("deleted the ") + wkind_name(u.sel.kind);
            world_delete(w, u.sel);  u.sel = WHit{};  u.dragging = false;  u.unsaved = true;
        }
        if (ImGui::IsKeyPressed(ImGuiKey_Escape)) { u.tool = WKind::None;  u.sel = WHit{};  u.dragging = false; }
    }
}

// ---- the picture on the map: flat outlines of every footprint, the selected one in amber, the place under the mouse ----
namespace we_draw {
inline void circle(double n, double e, double r, int segs = 48, bool fill = false) {        // GL axes: x east, z = -north, a hair above the ground
    glBegin(fill ? GL_TRIANGLE_FAN : GL_LINE_LOOP);
    if (fill) glVertex3f((float)e, 0.05f, (float)-n);
    for (int i = 0; i <= segs; ++i) { const double a = 2 * CAMRAY_PI * (i % segs) / segs;  glVertex3f((float)(e + r * std::cos(a)), 0.06f, (float)(-(n + r * std::sin(a)))); }
    glEnd();
}
inline void rect(double n0, double n1, double e0, double e1, bool fill = false) {
    glBegin(fill ? GL_QUADS : GL_LINE_LOOP);
    glVertex3f((float)e0, 0.06f, (float)-n0);  glVertex3f((float)e1, 0.06f, (float)-n0);  glVertex3f((float)e1, 0.06f, (float)-n1);  glVertex3f((float)e0, 0.06f, (float)-n1);
    glEnd();
}
inline void item(const World& w, WHit t, bool fill = false) {
    WProps p;
    if (!world_get(w, t, &p)) return;
    const double minr = 0.8;                                                      // thin trunks get a ring big enough to see and to click
    if (t.kind == WKind::Building) rect(p.n - p.a / 2, p.n + p.a / 2, p.e - p.b / 2, p.e + p.b / 2, fill);
    else circle(p.n, p.e, (t.kind == WKind::Tree || t.kind == WKind::Pillar) ? std::max(p.a, minr) : p.a, 48, fill);
}
inline void all(const World& w) {
    auto set = [](WKind k, float a) {
        switch (k) {
            case WKind::NoFly: glColor4f(1.00f, 0.25f, 0.30f, a);  break;
            case WKind::Pad: glColor4f(0.30f, 1.00f, 0.65f, a);  break;
            case WKind::Wind: glColor4f(0.55f, 0.75f, 1.00f, a);  break;
            default: glColor4f(0.25f, 0.95f, 1.00f, a);  break;
        }
    };
    for (int pass = 0; pass < 2; ++pass) {                                         // pass 0: a faint fill, pass 1: the outline
        const bool fill = pass == 0;
        const float a = fill ? 0.22f : 0.95f;
        for (size_t i = 0; i < w.solid.boxes.size(); ++i) if (!w.solid.boxes[i].hidden) { set(WKind::Building, a);  item(w, {WKind::Building, (int)i}, fill); }
        for (size_t i = 0; i < w.solid.cyls.size(); ++i) if (!w.solid.cyls[i].hidden) { set(WKind::Pillar, a);  item(w, {w.solid.cyls[i].tree ? WKind::Tree : WKind::Pillar, (int)i}, fill); }
        for (size_t i = 0; i < w.solid.zones.size(); ++i) { set(WKind::Wind, a);  item(w, {WKind::Wind, (int)i}, fill); }
        for (size_t i = 0; i < w.nofly.size(); ++i) { set(WKind::NoFly, a);  item(w, {WKind::NoFly, (int)i}, fill); }
        for (size_t i = 0; i < w.pads.size(); ++i) { set(WKind::Pad, a);  item(w, {WKind::Pad, (int)i}, fill); }
    }
}
}  // namespace we_draw

inline void world_editor_overlay(const WorldEditUi& u, const World& w, double t) {
    glPushAttrib(GL_ENABLE_BIT | GL_LINE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glDisable(GL_LIGHTING);  glDisable(GL_FOG);  glDisable(GL_TEXTURE_2D);  glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_LINE_SMOOTH);
    glLineWidth(1.6f);
    we_draw::all(w);
    WProps p;
    if (u.sel.ok() && world_get(w, u.sel, &p)) {                                       // the selected thing: thick amber, with a cross at its centre
        const float pulse = 0.75f + 0.25f * (float)std::sin(t * 5);
        glColor4f(1.0f, 0.71f, 0.20f, 0.30f);
        we_draw::item(w, u.sel, true);
        glColor4f(1.0f, 0.71f, 0.20f, pulse);  glLineWidth(3.5f);
        we_draw::item(w, u.sel);
        glLineWidth(2.0f);
        glBegin(GL_LINES);
        glVertex3f((float)(p.e - 0.8), 0.07f, (float)-p.n);  glVertex3f((float)(p.e + 0.8), 0.07f, (float)-p.n);
        glVertex3f((float)p.e, 0.07f, (float)-(p.n - 0.8));  glVertex3f((float)p.e, 0.07f, (float)-(p.n + 0.8));
        glEnd();
    }
    if (u.hover_ok) {
        const double step = edit_snap_step(u), hn = snap_to(u.hover_n, step), he = snap_to(u.hover_e, step);
        if (u.tool != WKind::None) {                                                   // a ghost of what the next click would place
            World ghost;
            const WHit g = world_add(ghost, u.tool, hn, he);
            glColor4f(1.0f, 1.0f, 1.0f, 0.9f);  glLineWidth(2.0f);
            we_draw::item(ghost, g);
        }
        glColor4f(1.0f, 1.0f, 1.0f, 0.9f);  glLineWidth(2.0f);
        we_draw::circle(hn, he, 0.5, 20);                                              // the snapped ground point under the mouse
    }
    glPopAttrib();
}

// ---- the panel ----
inline void world_editor_panel(WorldEditUi& u, World& w, const std::string& path, bool town_on, double drone_n, double drone_e) {
    const Colours& k = col();
    panel_begin("EDITOR", ImVec2(24, top_margin()), ImVec2(0, 0), 400);
    if (!town_on) ImGui::TextColored(k.amber, "The Town is off: switch it on in ENVIRONMENT to see and hit these things.");
    ImGui::TextDisabled("top of the screen is north");
    struct Tool { WKind kind;  const char* label; };
    static const Tool tools[7] = {{WKind::None, "Select"}, {WKind::Building, "+ Building"}, {WKind::Pillar, "+ Pillar"}, {WKind::Tree, "+ Tree"},
                                  {WKind::Wind, "+ Wind"}, {WKind::NoFly, "+ No-fly"}, {WKind::Pad, "+ Pad"}};
    const float bw = (ImGui::GetContentRegionAvail().x - 3 * ImGui::GetStyle().ItemSpacing.x) / 4;
    for (int i = 0; i < 7; ++i) {
        const bool on = u.tool == tools[i].kind;
        if (on) ImGui::PushStyleColor(ImGuiCol_Button, k.cyan_dim);
        if (ImGui::Button(tools[i].label, ImVec2(bw, 0))) u.tool = tools[i].kind;
        if (on) ImGui::PopStyleColor();
        if (i != 3 && i != 6) ImGui::SameLine();
    }
    ImGui::SetNextItemWidth(120 * fonts().scale);
    ImGui::Combo("Snap", &u.snap, "off\0" "0.5 m\0" "1 m\0" "2 m\0");
    ImGui::SameLine();
    if (ImGui::Button("Centre on drone")) { u.n = drone_n;  u.e = drone_e; }
    if (u.tool != WKind::None) ImGui::TextColored(k.amber, "click on the ground to put the %s there", wkind_name(u.tool));
    else ImGui::TextDisabled("click a thing to select it, drag to move it");
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("right-drag: pan the map   wheel: zoom   Delete: remove   Esc: let go");
    if (u.hover_ok) ImGui::TextDisabled("mouse:  north %.1f m   east %.1f m", u.hover_n, u.hover_e);
    else ImGui::TextDisabled(" ");
    ImGui::Separator();

    WProps p;
    if (u.sel.ok() && !world_get(w, u.sel, &p)) u.sel = WHit{};
    if (u.sel.ok()) {
        ImGui::TextColored(k.amber, "SELECTED: %s", wkind_name(u.sel.kind));
        bool ch = false;
        auto sl = [&](const char* id, double& v, float lo, float hi, const char* fmt) {
            float f = (float)v;
            ImGui::SetNextItemWidth(-FLT_MIN);
            if (ImGui::SliderFloat(id, &f, lo, hi, fmt)) { v = f;  ch = true; }
        };
        const bool box = u.sel.kind == WKind::Building, round_thing = !box;
        const bool tall = u.sel.kind != WKind::NoFly && u.sel.kind != WKind::Pad;
        sl("##n", p.n, -150, 150, "north  %.2f m");
        sl("##e", p.e, -150, 150, "east  %.2f m");
        if (box) { sl("##a", p.a, 1, 80, "length (north)  %.1f m");  sl("##b", p.b, 1, 80, "width (east)  %.1f m"); }
        if (round_thing) sl("##r", p.a, 0.1f, 40, "radius  %.2f m");
        if (tall) sl("##h", p.h, 0.5f, 60, "height  %.1f m");
        if (ch) { world_set(w, u.sel, p);  u.unsaved = true; }
        if (u.sel.kind == WKind::Wind && (size_t)u.sel.idx < w.solid.zones.size()) {
            Vec3& v = w.solid.zones[(size_t)u.sel.idx].vel;
            float f[3] = {(float)v.x, (float)v.y, (float)v.z};
            const char* nm[3] = {"##wn", "##we", "##wd"};
            const char* fm[3] = {"wind north  %.1f m/s", "wind east  %.1f m/s", "wind down  %.1f m/s"};
            for (int i = 0; i < 3; ++i) {
                ImGui::SetNextItemWidth(-FLT_MIN);
                if (ImGui::SliderFloat(nm[i], &f[i], -15, 15, fm[i])) { v = Vec3{f[0], f[1], f[2]};  u.unsaved = true; }
            }
        }
        if (ImGui::Button("Delete")) { world_delete(w, u.sel);  u.sel = WHit{};  u.unsaved = true;  u.message = "deleted"; }
    } else {
        ImGui::TextDisabled("nothing selected");
    }
    ImGui::Separator();
    ImGui::TextDisabled("%zu buildings, %zu pillars and trees, %zu wind columns, %zu no-fly circles, %zu pads", (size_t)std::count_if(w.solid.boxes.begin(), w.solid.boxes.end(), [](const Box& b) { return !b.hidden; }),
                        (size_t)std::count_if(w.solid.cyls.begin(), w.solid.cyls.end(), [](const Cyl& c) { return !c.hidden; }), w.solid.zones.size(),
                        w.nofly.size(), w.pads.size());
    ImGui::PopTextWrapPos();
    if (ImGui::Button("Save world.cfg")) {
        if (world_save(w, path)) { u.unsaved = false;  u.message = "saved to " + path; }
        else u.message = "COULD NOT WRITE " + path;
    }
    ImGui::SameLine();
    if (ImGui::Button("Reload from file")) {
        try { World f = World::load(path);  for (const Box& b : w.solid.boxes) if (b.hidden) f.solid.boxes.push_back(b);
            for (const Cyl& c : w.solid.cyls) if (c.hidden) f.solid.cyls.push_back(c);
            w = f;  u.sel = WHit{};  u.unsaved = false;  u.message = "loaded " + path; }
        catch (const std::exception& ex) { u.message = ex.what(); }
    }
    if (u.unsaved) ImGui::TextColored(k.amber, "changes not saved yet (the simulator already uses them)");
    if (!u.message.empty()) ImGui::TextWrapped("%s", u.message.c_str());
    ImGui::End();
}

}  // namespace gui
