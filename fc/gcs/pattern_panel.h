// pattern_panel.h: the PATTERNS window of the PLAN page. Draw a shape on the map, choose a pattern, make the points.
#pragma once
#include <string>
#include <vector>
#include "gcs_shell.h"
#include "patterns.h"

namespace patui {
struct State {
    pattern::List sn, se;                    // the shape drawn on the map
    bool open = false;
    int kind = 0, layers = 3, count = 12, turns = 1;
    float spacing = 8, angle = 0, width = 16, radius = 20, standoff = 8, base = 4, top = 15, height = 10;
    std::string msg;
};

inline void remove_near(State& p, float n, float e, float reach) {
    for (size_t i = 0; i < p.sn.size(); ++i)
        if (std::hypot(p.sn[i] - n, p.se[i] - e) <= reach) { p.sn.erase(p.sn.begin() + i);  p.se.erase(p.se.begin() + i);  return; }
}

inline void draw(const State& p) {          // call between BeginPlot and EndPlot
    if (p.sn.empty()) return;
    std::vector<double> x, y;
    for (size_t i = 0; i < p.sn.size(); ++i) { x.push_back(p.se[i]);  y.push_back(p.sn[i]); }
    if (p.open && p.kind != 1 && p.sn.size() >= 3) { x.push_back(p.se[0]);  y.push_back(p.sn[0]); }   // closed, except a corridor
    const ImVec4 c(0.4f, 1.0f, 0.4f, 0.9f);
    ImPlot::PlotLine("##shape", x.data(), y.data(), (int)x.size(), ImPlotSpec(ImPlotProp_LineColor, c, ImPlotProp_LineWeight, 1.5f));
    ImPlot::PlotScatter("##shape_pts", x.data(), y.data(), (int)p.sn.size(), ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Circle, ImPlotProp_MarkerSize, 4.0f));
}

inline void panel(State& p, plan::Plan& plan, int& sel, bool& fit) {
    if (!p.open) return;
    ImGui::SetNextWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x * 0.60f, 90), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("PATTERNS", &p.open, ImGuiWindowFlags_AlwaysAutoResize)) { ImGui::End();  return; }
    ImGui::Combo("pattern", &p.kind, "survey grid\0corridor\0circle\0structure scan\0");
    const char* hint[4] = {"draw the area: 3 corners or more", "draw the road: 2 points or more", "click the centre (none = the start)", "draw round the building: 2 points or more"};
    ImGui::TextDisabled("%s", hint[p.kind]);
    if (p.kind == 0) { ImGui::SliderFloat("line spacing m", &p.spacing, 2, 40, "%.0f");  ImGui::SliderFloat("direction deg", &p.angle, 0, 175, "%.0f"); }
    if (p.kind == 1) { ImGui::SliderFloat("width m", &p.width, 0, 60, "%.0f");  ImGui::SliderFloat("line spacing m", &p.spacing, 2, 40, "%.0f"); }
    if (p.kind == 2) { ImGui::SliderFloat("radius m", &p.radius, 3, 90, "%.0f");  ImGui::SliderInt("points", &p.count, 4, 36);  ImGui::SliderInt("turns", &p.turns, 1, 5); }
    if (p.kind == 3) {
        ImGui::SliderFloat("stand off m", &p.standoff, 3, 30, "%.0f");  ImGui::SliderFloat("lowest m", &p.base, 1, 50, "%.0f");
        ImGui::SliderFloat("highest m", &p.top, 1, 100, "%.0f");  ImGui::SliderInt("rings", &p.layers, 1, 8);  ImGui::SliderInt("points per ring", &p.count, 4, 24);
    } else ImGui::SliderFloat("height m", &p.height, 1, 100, "%.0f");

    pattern::Points pts;
    if (p.kind == 0) pts = pattern::survey(p.sn, p.se, p.spacing, p.angle, p.height);
    if (p.kind == 1) pts = pattern::corridor(p.sn, p.se, p.width, p.spacing, p.height);
    if (p.kind == 2) pts = pattern::circle(p.sn.empty() ? 0 : p.sn[0], p.se.empty() ? 0 : p.se[0], p.radius, p.height, p.count, p.turns);
    if (p.kind == 3) pts = pattern::structure(p.sn, p.se, p.standoff, p.base, p.top, p.layers, p.count);
    const bool fits = (int)pts.size() < MISSION_MAX;
    ImGui::Text("makes %d points (the drone holds %d)", (int)pts.size(), MISSION_MAX);
    ImGui::BeginDisabled(pts.empty() || !fits);
    if (ImGui::Button("Make the plan", ImVec2(150, 0))) { plan.pts = pts;  sel = -1;  fit = true;  p.msg = "plan replaced: check it, then Send"; }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Clear shape")) { p.sn.clear();  p.se.clear(); }
    if (!p.msg.empty()) ImGui::TextWrapped("%s", p.msg.c_str());
    ImGui::End();
}
}  // namespace patui
