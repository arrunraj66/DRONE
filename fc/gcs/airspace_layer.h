// airspace_layer.h: airport rings on the PLAN map (piece M6d). Reads config/airports.cfg (see libs/airspace.h), draws for each airport the
// 5 km, 8 km and 12 km rings measured from the airport edge (a circle drawn that far outside the point and edge distance you typed),
// and lets the plan checks warn about legs inside them. Off until you tick "airports". A planning reminder, NOT the legal map.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include "airspace.h"
#include "gui.h"
#include "plots.h"

namespace airui {

struct Layer {
    airspace::Parsed ap;  bool tried = false, show = false;
    std::string path = "config/airports.cfg", msg;
};

inline void reload(Layer& L) {
    L.tried = true;
    L.ap = airspace::load(L.path);
    char b[200];
    if (L.ap.ok) std::snprintf(b, sizeof b, "%d airport(s) read from %s", (int)L.ap.list.size(), L.path.c_str());
    else std::snprintf(b, sizeof b, "%s: %s", L.path.c_str(), L.ap.error.c_str());
    L.msg = b;
}

inline bool active(const Layer& L) { return L.ap.ok && L.show && !L.ap.list.empty(); }

inline void toolbar(Layer& L) {
    if (!L.tried) reload(L);
    if (ImGui::GetContentRegionAvail().x > 130) ImGui::SameLine();
    if (!L.ap.ok || L.ap.list.empty()) {
        ImGui::TextDisabled(L.ap.ok ? "(no airports)" : "(airports: error)");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s\nOne line per airport:  airport <lat> <lon> <metres from that point to the airport edge> <name>", L.msg.c_str());
        return;
    }
    ImGui::Checkbox("airports", &L.show);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("rings 5, 8 and 12 km from the airport edge, and warnings for legs inside them.\n%s\nA reminder only: always check the Digital Sky map before flying.", L.msg.c_str());
    ImGui::SameLine();  if (ImGui::SmallButton("reread##air")) reload(L);
}

inline void ring(ImDrawList* dl, const geo::Origin& o, const airspace::Airport& a, double radius_m, ImU32 line, ImU32 fill) {
    const auto c = geo::to_local(a.lat, a.lon, 0, o);                    // x = north, y = east
    ImVec2 pts[97];
    for (int i = 0; i < 96; ++i) {
        const double t = 6.283185307179586 * i / 96;
        pts[i] = ImPlot::PlotToPixels(c.y + radius_m * std::sin(t), c.x + radius_m * std::cos(t));
    }
    if (fill) dl->AddConvexPolyFilled(pts, 96, fill);
    pts[96] = pts[0];
    dl->AddPolyline(pts, 97, line, 0, 1.5f);
}

inline void draw(const Layer& L, const geo::Origin& o) {
    if (!active(L)) return;
    ImDrawList* dl = ImPlot::GetPlotDrawList();
    ImPlot::PushPlotClipRect();
    for (const airspace::Airport& a : L.ap.list) {
        ring(dl, o, a, a.perimeter_m + airspace::LIMITED_M, IM_COL32(240, 220, 60, 200), 0);
        ring(dl, o, a, a.perimeter_m + airspace::YELLOW_M, IM_COL32(255, 170, 40, 220), IM_COL32(255, 170, 40, 28));
        ring(dl, o, a, a.perimeter_m + airspace::RED_M, IM_COL32(235, 60, 60, 240), IM_COL32(235, 60, 60, 45));
        const auto c = geo::to_local(a.lat, a.lon, 0, o);
        const ImVec2 p = ImPlot::PlotToPixels(c.y, c.x);
        dl->AddCircleFilled(p, 4, IM_COL32(255, 255, 255, 255));
        dl->AddText(ImVec2(p.x + 7, p.y - 7), IM_COL32(255, 255, 255, 255), a.name.c_str());
    }
    const char* note = "airport rings 5 / 8 / 12 km - check Digital Sky before flying";
    const ImVec2 pp = ImPlot::GetPlotPos(), ps = ImPlot::GetPlotSize(), ts = ImGui::CalcTextSize(note);
    const ImVec2 p(pp.x + ps.x - ts.x - 10, pp.y + 6);
    dl->AddRectFilled(ImVec2(p.x - 4, p.y - 2), ImVec2(p.x + ts.x + 4, p.y + ts.y + 2), IM_COL32(0, 0, 0, 150));
    dl->AddText(p, IM_COL32(255, 220, 160, 255), note);
    ImPlot::PopPlotClipRect();
}

}  // namespace airui
