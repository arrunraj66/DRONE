// world_layer.h: the simulated world drawn behind the plan on the PLAN map (piece M6a): buildings, pillars, trees, wind columns, no-fly circles
// and landing pads from config/world.cfg (the file the viewer reads). Call draw() inside an ImPlot plot, before the other items.
#pragma once
#include <cmath>
#include <cstdio>
#include <exception>
#include <string>
#include "gui.h"
#include "plots.h"
#include "world.h"

namespace worldui {

struct Layer {
    World w;  bool loaded = false, tried = false, show = true;
    std::string path = "config/world.cfg", msg;
};

inline void reload(Layer& L) {
    L.tried = true;
    try {
        L.w = World::load(L.path);  L.loaded = true;
        char b[160];  std::snprintf(b, sizeof b, "world: %zu buildings, %zu round things, %zu wind columns, %zu no-fly, %zu pads", L.w.solid.boxes.size(), L.w.solid.cyls.size(), L.w.solid.zones.size(), L.w.nofly.size(), L.w.pads.size());
        L.msg = b;
    } catch (const std::exception& e) { L.w = World();  L.loaded = false;  L.msg = std::string("no world drawn: ") + e.what(); }
}

inline ImVec2 px(double east, double north) { return ImPlot::PlotToPixels(east, north); }
inline float len_px(double metres) { return std::fabs(px(metres, 0).x - px(0, 0).x); }

inline void draw(const Layer& L) {
    if (!L.loaded || !L.show) return;
    ImDrawList* dl = ImPlot::GetPlotDrawList();
    ImPlot::PushPlotClipRect();
    const ImU32 wall = IM_COL32(150, 165, 185, 255), roof = IM_COL32(70, 85, 105, 235), text = IM_COL32(215, 225, 240, 230);
    for (const Circle& c : L.w.nofly) {
        const ImVec2 p = px(c.e, c.n);  const float r = len_px(c.r);
        dl->AddCircleFilled(p, r, IM_COL32(255, 60, 60, 40), 48);  dl->AddCircle(p, r, IM_COL32(255, 80, 80, 200), 48, 2.0f);
        dl->AddText(ImVec2(p.x - 20, p.y - 7), IM_COL32(255, 120, 120, 230), "no fly");
    }
    for (const WindZone& z : L.w.solid.zones) {
        const ImVec2 p = px(z.e, z.n);  const float r = len_px(z.r);
        dl->AddCircleFilled(p, r, IM_COL32(60, 140, 255, 35), 48);  dl->AddCircle(p, r, IM_COL32(90, 160, 255, 170), 48, 1.5f);
        const float sp = (float)std::hypot(z.vel.x, z.vel.y);                       // the arrow shows where the air goes (north up on the screen)
        if (sp > 0.1f) {
            const ImVec2 tip(p.x + (float)z.vel.y / sp * r * 0.7f, p.y - (float)z.vel.x / sp * r * 0.7f), back(p.x - (tip.x - p.x), p.y - (tip.y - p.y));
            dl->AddLine(back, tip, IM_COL32(120, 180, 255, 230), 2.0f);
            const ImVec2 d((tip.x - back.x) / (2 * r * 0.7f), (tip.y - back.y) / (2 * r * 0.7f)), nrm(-d.y, d.x);
            dl->AddTriangleFilled(tip, ImVec2(tip.x - d.x * 9 + nrm.x * 5, tip.y - d.y * 9 + nrm.y * 5), ImVec2(tip.x - d.x * 9 - nrm.x * 5, tip.y - d.y * 9 - nrm.y * 5), IM_COL32(120, 180, 255, 230));
            char t[32];  std::snprintf(t, sizeof t, "wind %.0f m/s", sp);  dl->AddText(ImVec2(p.x - 28, p.y + r * 0.75f), IM_COL32(150, 195, 255, 230), t);
        }
    }
    for (const Circle& c : L.w.pads) {
        const ImVec2 p = px(c.e, c.n);  const float r = len_px(c.r);
        dl->AddCircle(p, r, IM_COL32(70, 230, 150, 230), 32, 2.0f);  dl->AddText(ImVec2(p.x - 4, p.y - 7), IM_COL32(70, 230, 150, 255), "H");
    }
    for (const Box& b : L.w.solid.boxes) {
        const ImVec2 a = px(b.e0, b.n1), c = px(b.e1, b.n0);
        dl->AddRectFilled(a, c, roof);  dl->AddRect(a, c, wall, 0, 0, 1.5f);
        char t[24];  std::snprintf(t, sizeof t, "%.0f m", b.h);
        if (c.x - a.x > 34 && c.y - a.y > 18) dl->AddText(ImVec2((a.x + c.x) / 2 - 12, (a.y + c.y) / 2 - 7), text, t);
    }
    for (const Cyl& c : L.w.solid.cyls) {
        const ImVec2 p = px(c.e, c.n);
        if (c.tree) dl->AddCircleFilled(p, std::max(5.0f, len_px(std::max(1.5, c.h * 0.3))), IM_COL32(50, 150, 80, 90), 20);
        dl->AddCircleFilled(p, std::max(3.0f, len_px(c.r)), c.tree ? IM_COL32(120, 90, 60, 255) : wall, 14);
    }
    ImPlot::PopPlotClipRect();
}

}  // namespace worldui
