// terrain_layer.h: the ground height on the PLAN map (piece M6c). Reads maps/terrain/terrain.asc (made by tools/fetch_dem.py), shades the map
// by how far the ground is above (orange) or below (blue) the drone's home, shows the height under the mouse, and (with plan_terrain.h)
// lets the plan checks warn about legs close to the ground. Off until you tick "ground". Draw inside an ImPlot plot (x east, y north).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <fstream>
#include <string>
#include "gui.h"
#include "plots.h"
#include "terrain.h"

namespace terrainui {

struct Layer {
    terrain::Grid g;  bool loaded = false, tried = false, show = false;
    std::string path = "maps/terrain/terrain.asc", msg, attribution, note;
};

inline void reload(Layer& L) {
    L.tried = true;  L.attribution.clear();
    std::string err;
    L.g = terrain::load(L.path, err);
    L.loaded = L.g.ok();
    if (!L.loaded) { L.msg = "no ground data: " + err + " (see tools/fetch_dem.py)";  return; }
    float lo = 1e9f, hi = -1e9f;
    for (float v : L.g.z) if (v > (float)L.g.nodata + 0.5f) { lo = std::min(lo, v);  hi = std::max(hi, v); }
    char b[160];  std::snprintf(b, sizeof b, "ground: %d x %d points, %.0f to %.0f m above sea level", L.g.ncols, L.g.nrows, lo, hi);
    L.msg = b;
    std::ifstream f(L.path.substr(0, L.path.find_last_of('/') + 1) + "attribution.txt");
    std::getline(f, L.attribution);
    if (L.attribution.size() > 220) L.attribution.resize(220);
}

inline void toolbar(Layer& L) {
    if (!L.tried) reload(L);
    if (ImGui::GetContentRegionAvail().x > 130) ImGui::SameLine();
    if (!L.loaded) { ImGui::TextDisabled("(no ground data)");  if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", L.msg.c_str());  return; }
    ImGui::Checkbox("ground", &L.show);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("shade the map by ground height and warn about legs near the ground.\n%s\n%s", L.msg.c_str(), L.note.c_str());
}

inline void draw(Layer& L, const geo::Origin& o) {
    L.note.clear();
    if (!L.loaded || !L.show) return;
    bool have;  const double gh = L.g.height(o.lat_deg, o.lon_deg, have);
    if (!have) { L.note = "home is outside the downloaded ground area: no warnings";  return; }
    double npd, epd;  geo::metres_per_degree(o.lat_deg, npd, epd);
    const ImPlotRect lim = ImPlot::GetPlotLimits();
    const ImVec2 a = ImPlot::PlotToPixels(0, 0), b = ImPlot::PlotToPixels(1, 0);
    const double px_per_m = std::fabs(b.x - a.x);
    const int stride = std::max(1, (int)std::ceil(5.0 / std::max(1e-6, px_per_m * L.g.cell * epd)));       // keep squares at least 5 pixels wide
    double lat0, lon0, lat1, lon1, alt;
    geo::from_local({lim.Y.Min, lim.X.Min, 0}, o, lat0, lon0, alt);  geo::from_local({lim.Y.Max, lim.X.Max, 0}, o, lat1, lon1, alt);
    const int c0 = std::max(0, (int)std::floor((lon0 - L.g.west) / L.g.cell)), c1 = std::min(L.g.ncols - 1, (int)std::floor((lon1 - L.g.west) / L.g.cell));
    const int r0 = std::max(0, (int)std::floor((L.g.north() - lat1) / L.g.cell)), r1 = std::min(L.g.nrows - 1, (int)std::floor((L.g.north() - lat0) / L.g.cell));
    double span = 20;                                                          // colour scale: at least +-20 m, else the biggest rise in the grid
    for (float v : L.g.z) if (v > (float)L.g.nodata + 0.5f) span = std::max(span, std::fabs(v - gh));
    ImDrawList* dl = ImPlot::GetPlotDrawList();
    ImPlot::PushPlotClipRect();
    for (int r = r0 - r0 % stride; r <= r1; r += stride) for (int c = c0 - c0 % stride; c <= c1; c += stride) {
        const float v = L.g.at(c, r);
        if (v <= (float)L.g.nodata + 0.5f) continue;
        const double rise = v - gh, t = std::min(1.0, std::fabs(rise) / span);
        const ImU32 col = rise >= 0 ? IM_COL32(255, 140, 40, (int)(25 + 95 * t)) : IM_COL32(60, 140, 255, (int)(25 + 95 * t));
        const double nn = (L.g.north() - r * L.g.cell - o.lat_deg) * npd, ns = (L.g.north() - (r + stride) * L.g.cell - o.lat_deg) * npd;
        const double ew = (L.g.west + c * L.g.cell - o.lon_deg) * epd, ee = (L.g.west + (c + stride) * L.g.cell - o.lon_deg) * epd;
        dl->AddRectFilled(ImPlot::PlotToPixels(ew, nn), ImPlot::PlotToPixels(ee, ns), col);
    }
    if (!L.attribution.empty()) {
        const ImVec2 pp = ImPlot::GetPlotPos(), ts = ImGui::CalcTextSize(L.attribution.c_str());
        const ImVec2 p(pp.x + 6, pp.y + 4);
        dl->AddRectFilled(ImVec2(p.x - 4, p.y - 2), ImVec2(p.x + ts.x + 4, p.y + ts.y + 2), IM_COL32(0, 0, 0, 150));
        dl->AddText(p, IM_COL32(230, 235, 240, 255), L.attribution.c_str());
    }
    ImPlot::PopPlotClipRect();
    if (ImPlot::IsPlotHovered()) {                                            // the ground under the mouse
        const ImPlotPoint m = ImPlot::GetPlotMousePos();
        double la, lo2, al;  geo::from_local({m.y, m.x, 0}, o, la, lo2, al);
        bool h2;  const double z = L.g.height(la, lo2, h2);
        if (h2) ImGui::SetTooltip("ground %.0f m above sea level (%+.0f m from home)", z, std::round(z - gh) + 0.0);
    }
}

}  // namespace terrainui
