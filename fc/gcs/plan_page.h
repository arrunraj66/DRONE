// plan_page.h: the PLAN page of the ground station (piece M4): the map with points you click and drag, the waypoint table,
// the checks and the fence, files for Mission Planner, and the buttons that talk to the drone. The logic is in libs/plan.h.
#pragma once
#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "gcs_shell.h"
#include "instruments.h"
#include "plan.h"
#include "plan_world.h"
#include "world_layer.h"
#include "tile_layer.h"
#include "plan_terrain.h"
#include "terrain_layer.h"
#include "plan_airspace.h"
#include "airspace_layer.h"
#include "pattern_panel.h"
#include "kml.h"

namespace planui {

struct State {
    plan::Plan plan;
    patui::State pat;                      // flight patterns and the drawn shape
    int sel = -1;                          // the selected point, -1 for none
    int tool = 0;                          // what a click on the map does: 0 adds a point, 1 adds a corner of the fence
    float speed = 5.0f, climb = 2.0f, new_h = 6.0f;
    bool fit = true;                       // fit the map view to everything on the next frame
    long seen_download = 0;  bool auto_got = false, was_ok = false;
    worldui::Layer world;                  // the simulated world (config/world.cfg), drawn behind the plan
    tileui::Layer tiles;                   // map pictures from the maps/ folder, drawn behind everything
    terrainui::Layer ground;               // ground heights (maps/terrain/terrain.asc): shading and warnings, off until ticked
    airui::Layer airports;                 // airport rings from config/airports.cfg: rings and warnings, off until ticked
    char file[160] = "plans/plan.waypoints";
    std::string msg;                       // what the last file action did
    std::vector<std::string> files;  bool files_read = false;
};

// where the drone started (the (0, 0) of the map). Without a drone the simulator's example place is used for files.
inline geo::Origin drone_origin(const VehicleState& s, bool& known) {
    known = s.have_home;  geo::Origin o;
    if (known) { o.lat_deg = s.home_lat_deg;  o.lon_deg = s.home_lon_deg;  o.alt_m = s.home_alt_m; }
    else { o.lat_deg = 47.397;  o.lon_deg = 8.545;  o.alt_m = 488; }
    return o;
}

inline void read_files(State& st) {
    st.files.clear();  st.files_read = true;
    std::error_code ec;  std::filesystem::directory_iterator it("plans", ec), end;
    for (; !ec && it != end; it.increment(ec)) {
        const std::string ext = it->path().extension().string();
        if (ext == ".waypoints" || ext == ".txt") st.files.push_back(it->path().string());
    }
    std::sort(st.files.begin(), st.files.end());
}

inline void save_file(State& st, const VehicleState& s) {
    bool known;  const geo::Origin o = drone_origin(s, known);
    const std::filesystem::path p(st.file);  std::error_code ec;
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path(), ec);
    std::ofstream f(p, std::ios::binary);
    if (!f) { st.msg = std::string("cannot write ") + st.file;  return; }
    f << plan::export_wpl(st.plan, o);
    st.msg = "saved " + std::to_string(st.plan.items()) + " items to " + st.file + (known ? "" : " (no drone: the start is the simulator's example place)");
    st.files_read = false;
}

inline void load_file(State& st, const VehicleState& s) {
    std::ifstream f(st.file, std::ios::binary);
    if (!f) { st.msg = std::string("cannot open ") + st.file;  return; }
    std::stringstream ss;  ss << f.rdbuf();
    bool known;  const geo::Origin o = drone_origin(s, known);
    const plan::ImportResult r = plan::import_wpl(ss.str(), o, known);
    if (!r.ok) { st.msg = r.error;  return; }
    st.plan.pts = r.plan.pts;  st.plan.land_at_end = r.plan.land_at_end;  st.plan.repeat = r.plan.repeat;  st.sel = -1;  st.fit = true;
    st.msg = "loaded " + std::to_string(st.plan.items()) + " items";
    for (size_t i = 0; i < r.notes.size() && i < 3; ++i) st.msg += "; " + r.notes[i];
    if (r.notes.size() > 3) st.msg += "; ...";
}

inline void send_plan(GcsLink& link, const VehicleState& s, const plan::Plan& p) {
    double npd, epd;  geo::metres_per_degree(s.home_lat_deg, npd, epd);
    std::vector<Waypoint> out = plan::expand(p);                      // places are still metres: make them degrees
    for (Waypoint& w : out) if (w.cmd == DoCmd::None) { w.lat_deg = s.home_lat_deg + w.lat_deg / npd;  w.lon_deg = s.home_lon_deg + w.lon_deg / epd; }
    GeoFence f;
    auto shape = [&](bool keep_out, const std::vector<float>& n, const std::vector<float>& e) {
        if (n.size() < 3 || f.nzones >= FENCE_ZONES_MAX || f.npts + (int)n.size() > FENCE_PTS_MAX) return;
        f.zone[f.nzones++] = FenceZone{keep_out, f.npts, (int)n.size()};
        for (size_t i = 0; i < n.size(); ++i) { f.lat[f.npts] = s.home_lat_deg + n[i] / npd;  f.lon[f.npts] = s.home_lon_deg + e[i] / epd;  ++f.npts; }
    };
    shape(false, p.fence.poly_n, p.fence.poly_e);
    for (const plan::Shape& z : p.fence.nogo) shape(true, z.n, z.e);
    RallyList r;
    for (const plan::Spot& q : p.rally) if (r.n < RALLY_MAX) { r.lat[r.n] = s.home_lat_deg + q.n / npd;  r.lon[r.n] = s.home_lon_deg + q.e / epd;  ++r.n; }
    link.upload_mission(out);
    link.upload_fence(f);                                             // empty ones clear what the drone had
    link.upload_rally(r);
}

inline int nearest_corner(const plan::Fence& f, float n, float e, float reach) {
    int best = -1;  float bd = reach;
    for (size_t i = 0; i < f.poly_n.size(); ++i) { const float d = std::hypot(f.poly_n[i] - n, f.poly_e[i] - e);  if (d <= bd) { bd = d;  best = (int)i; } }
    return best;
}
inline float r1(double v) { return (float)(std::round(v * 10) / 10); }          // to 0.1 m

// how much of the width the map takes: less on a small window, so the table and the buttons keep their room
inline float map_share() { return ImGui::GetIO().DisplaySize.x < 1400.0f ? 0.46f : 0.60f; }
inline float mid_share() { const float m = map_share();  return m + (1.0f - m) * 0.52f; }

// ---------------------------------------------------------------- the map
inline void map_panel(State& st, const VehicleState& s, const History& hist, const std::vector<plan::Issue>& issues) {
    const gui::Colours& k = gui::col();
    gcsui::place("Map", 0.0f, 0.0f, map_share(), 1.0f);
    plan::Fence& pf = st.plan.fence;
    ImGui::TextUnformatted("a click on the map adds:");  ImGui::SameLine();
    ImGui::RadioButton("a point", &st.tool, 0);  ImGui::SameLine();
    ImGui::RadioButton("a fence corner", &st.tool, 1);  ImGui::SameLine();
    if (ImGui::SmallButton("fit view")) st.fit = true;
    ImGui::SameLine();  ImGui::Checkbox("world", &st.world.show);
    ImGui::SameLine();  if (ImGui::SmallButton("reload")) { worldui::reload(st.world);  st.fit = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("read %s again.  %s", st.world.path.c_str(), st.world.msg.c_str());
    ImGui::RadioButton("a shape corner", &st.tool, 2);  ImGui::SameLine();
    if (ImGui::Button("patterns...")) { st.pat.open = !st.pat.open;  st.tool = st.pat.open ? 2 : 0; }
    ImGui::RadioButton("a no-go corner", &st.tool, 3);  ImGui::SameLine();
    ImGui::RadioButton("a rally point", &st.tool, 4);  ImGui::SameLine();
    if (ImGui::Button("next area") && !pf.nogo.empty() && !pf.nogo.back().n.empty()) pf.nogo.push_back({});
    tileui::toolbar(st.tiles);
    terrainui::toolbar(st.ground);
    airui::toolbar(st.airports);
    double dn = 0, de = 0, tn = 0, te = 0;
    if (s.have_home) to_map(s, s.lat_deg, s.lon_deg, dn, de);
    const bool tgt = s.have_home && s.have_target && s.custom_mode >> 8;
    if (tgt) to_map(s, s.target_lat_deg, s.target_lon_deg, tn, te);
    double span = 15.0;                                                    // what the view must hold (never closer than 15 m across)
    auto grow = [&](double n, double e) { span = std::max({span, std::fabs(n) * 1.3, std::fabs(e) * 1.3}); };
    grow(dn, de);  if (tgt) grow(tn, te);
    for (const plan::Point& q : st.plan.pts) grow(q.n, q.e);
    for (size_t i = 0; i < pf.poly_n.size(); ++i) grow(pf.poly_n[i], pf.poly_e[i]);
    for (const plan::Shape& z : pf.nogo) for (size_t i = 0; i < z.n.size(); ++i) grow(z.n[i], z.e[i]);
    for (const plan::Spot& q : st.plan.rally) grow(q.n, q.e);
    if (pf.circle_on) span = std::max(span, pf.radius * 1.15);
    if (st.world.loaded && st.world.show) {                                // the view holds the whole simulated world too
        for (const Box& b : st.world.w.solid.boxes) { grow(b.n0, b.e0);  grow(b.n1, b.e1); }
        for (const Circle& c : st.world.w.nofly) grow(std::fabs(c.n) + c.r, std::fabs(c.e) + c.r);
    }
    const ImVec2 av = ImGui::GetContentRegionAvail();
    const double asp = av.x / std::max(1.0f, av.y - 30);
    const double xh = asp >= 1 ? span * asp : span, yh = asp >= 1 ? span : span / asp;
    const ImVec4 fence_c(1.0f, 0.35f, 0.35f, 0.9f);
    bool on_point = false;
    if (ImPlot::BeginPlot("##map", ImVec2(-1, av.y - 30), ImPlotFlags_NoMouseText | ImPlotFlags_NoLegend | ImPlotFlags_NoMenus | ImPlotFlags_Equal)) {
        ImPlot::SetupAxes("east m", "north m", ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
        const ImGuiCond cond = st.fit ? ImGuiCond_Always : ImGuiCond_Once;
        ImPlot::SetupAxisLimits(ImAxis_X1, -xh, xh, cond);  ImPlot::SetupAxisLimits(ImAxis_Y1, -yh, yh, cond);
        st.fit = false;
        { bool known_o;  const geo::Origin og = drone_origin(s, known_o);  tileui::draw(st.tiles, og);  terrainui::draw(st.ground, og);  airui::draw(st.airports, og); }
        worldui::draw(st.world);
        if (pf.circle_on) {
            double cx[65], cy[65];
            for (int i = 0; i <= 64; ++i) { const double a = i * 6.283185307 / 64;  cx[i] = pf.radius * std::sin(a);  cy[i] = pf.radius * std::cos(a); }
            ImPlot::PlotLine("##fence_c", cx, cy, 65, ImPlotSpec(ImPlotProp_LineColor, fence_c, ImPlotProp_LineWeight, 1.5f));
        }
        if (pf.poly_n.size() >= 2) {
            std::vector<double> px, py;
            for (size_t i = 0; i < pf.poly_n.size(); ++i) { px.push_back(pf.poly_e[i]);  py.push_back(pf.poly_n[i]); }
            if (pf.poly_on()) { px.push_back(pf.poly_e[0]);  py.push_back(pf.poly_n[0]); }
            ImPlot::PlotLine("##fence_p", px.data(), py.data(), (int)px.size(), ImPlotSpec(ImPlotProp_LineColor, fence_c, ImPlotProp_LineWeight, 1.5f));
        }
        patui::draw(st.pat);
        for (size_t z = 0; z < pf.nogo.size(); ++z) {                      // no-go areas, filled in outline
            const plan::Shape& a = pf.nogo[z];
            if (a.n.empty()) continue;
            std::vector<double> x, y;
            for (size_t i = 0; i < a.n.size(); ++i) { x.push_back(a.e[i]);  y.push_back(a.n[i]); }
            if (a.n.size() >= 3) { x.push_back(a.e[0]);  y.push_back(a.n[0]); }
            char id[24];  std::snprintf(id, sizeof id, "##nogo%d", (int)z);
            ImPlot::PlotLine(id, x.data(), y.data(), (int)x.size(), ImPlotSpec(ImPlotProp_LineColor, ImVec4(1.0f, 0.2f, 0.9f, 1.0f), ImPlotProp_LineWeight, 2.5f));
            ImPlot::PlotScatter(id, x.data(), y.data(), (int)a.n.size(), ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Circle, ImPlotProp_MarkerSize, 4.0f));
            ImPlot::PlotText("no-go", a.e[0], a.n[0], ImVec2(0, -12));
        }
        for (const plan::Spot& q : st.plan.rally) {
            const double x = q.e, y = q.n;
            ImPlot::PlotScatter("##rally", &x, &y, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Up, ImPlotProp_MarkerSize, 9.0f));
            ImPlot::PlotText("rally", x, y, ImVec2(0, 14));
        }
        const double zx = 0, zy = 0;
        if (!hist.t.empty()) ImPlot::PlotLine("track", hist.pe.data(), hist.pn.data(), (int)hist.t.size());
        ImPlot::PlotScatter("start", &zx, &zy, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Square, ImPlotProp_MarkerSize, 8.0f));
        if (tgt) ImPlot::PlotScatter("target", &te, &tn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Cross, ImPlotProp_MarkerSize, 12.0f));
        if (s.have_home) ImPlot::PlotScatter("drone", &de, &dn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Diamond, ImPlotProp_MarkerSize, 10.0f));
        float pn = 0, pe = 0;                                              // the legs: red when the checks complain about the leg's end point
        for (size_t i = 0; i < st.plan.pts.size(); ++i) {
            bool bad = false, warn = false;
            for (const plan::Issue& is : issues) { if (is.bad && is.item == (int)i) bad = true;  if (!is.bad && is.item == (int)i) warn = true; }
            const double lx[2] = {pe, st.plan.pts[i].e}, ly[2] = {pn, st.plan.pts[i].n};
            char id[24];  std::snprintf(id, sizeof id, "##leg%d", (int)i);
            ImPlot::PlotLine(id, lx, ly, 2, ImPlotSpec(ImPlotProp_LineColor, bad ? k.red : warn ? k.amber : k.cyan, ImPlotProp_LineWeight, 2.0f));
            pn = st.plan.pts[i].n;  pe = st.plan.pts[i].e;
        }
        for (size_t i = 0; i < st.plan.pts.size(); ++i) {                  // the points can be dragged
            plan::Point& q = st.plan.pts[i];
            double x = q.e, y = q.n;  bool clicked = false, hovered = false, held = false;
            const bool sel = (int)i == st.sel;
            if (ImPlot::DragPoint(100 + (int)i, &x, &y, sel ? k.amber : k.cyan, sel ? 8.0f : 6.0f, 0, &clicked, &hovered, &held)) { q.e = r1(x);  q.n = r1(y); }
            if (clicked || held) st.sel = (int)i;
            if (hovered || held) on_point = true;
            char t[16];  std::snprintf(t, sizeof t, "%d", (int)i + 1);  if (st.plan.pts.size() <= 40 || sel || i % 10 == 9) ImPlot::PlotText(t, q.e, q.n, ImVec2(10, -10));
        }
        for (size_t i = 0; i < pf.poly_n.size(); ++i) {                    // so can the corners of the fence
            double x = pf.poly_e[i], y = pf.poly_n[i];  bool hv = false, hd = false;
            if (ImPlot::DragPoint(500 + (int)i, &x, &y, fence_c, 5.0f, 0, nullptr, &hv, &hd)) { pf.poly_e[i] = r1(x);  pf.poly_n[i] = r1(y); }
            if (hv || hd) on_point = true;
        }
        const ImPlotPoint m = ImPlot::GetPlotMousePos();
        const float mn = r1(m.y), me = r1(m.x);
        const ImPlotRect lim = ImPlot::GetPlotLimits();
        const float reach = 14.0f * (float)((lim.X.Max - lim.X.Min) / std::max(1.0f, ImPlot::GetPlotSize().x));          // 14 pixels, in metres
        const ImVec2 pp = ImPlot::GetPlotPos(), ps = ImPlot::GetPlotSize();
        const bool over = ImGui::IsMouseHoveringRect(pp, ImVec2(pp.x + ps.x, pp.y + ps.y));        // (IsPlotHovered is false right on a draggable point)
        if (ImPlot::IsPlotHovered()) {
            if (ImGui::IsMouseReleased(0) && !on_point && ImGui::GetIO().MouseDragMaxDistanceSqr[0] < 25.0f) {        // a click, not a pan
                if (st.tool == 0) {
                    if ((int)st.plan.pts.size() < MISSION_MAX) {
                        plan::Point q;  q.n = mn;  q.e = me;  q.h = st.new_h;
                        const int at = ImGui::GetIO().KeyCtrl ? plan::best_insert(st.plan, mn, me) : (int)st.plan.pts.size();
                        st.plan.pts.insert(st.plan.pts.begin() + at, q);  st.sel = at;
                    }
                } else if (st.tool == 1) { pf.poly_n.push_back(mn);  pf.poly_e.push_back(me); }
                else if (st.tool == 2) { st.pat.sn.push_back(mn);  st.pat.se.push_back(me); }
                else if (st.tool == 3) { if (pf.nogo.empty()) pf.nogo.push_back({});  pf.nogo.back().n.push_back(mn);  pf.nogo.back().e.push_back(me); }
                else st.plan.rally.push_back({mn, me});
            }
        }
        if (over && ImGui::IsMouseClicked(1)) {                             // a right click removes the point under the mouse
            if (st.tool == 0) { const int i = plan::nearest_point(st.plan, mn, me, reach);  if (i >= 0) { st.plan.pts.erase(st.plan.pts.begin() + i);  st.sel = -1; } }
            else if (st.tool == 2) patui::remove_near(st.pat, mn, me, reach);
            else if (st.tool == 3) {
                for (plan::Shape& a : pf.nogo) for (size_t i = 0; i < a.n.size(); ++i)
                    if (std::hypot(a.n[i] - mn, a.e[i] - me) <= reach) { a.n.erase(a.n.begin() + i);  a.e.erase(a.e.begin() + i);  break; }
            } else if (st.tool == 4) {
                for (size_t i = 0; i < st.plan.rally.size(); ++i) if (std::hypot(st.plan.rally[i].n - mn, st.plan.rally[i].e - me) <= reach) { st.plan.rally.erase(st.plan.rally.begin() + i);  break; }
            }
            else { const int i = nearest_corner(pf, mn, me, reach);  if (i >= 0) { pf.poly_n.erase(pf.poly_n.begin() + i);  pf.poly_e.erase(pf.poly_e.begin() + i); } }
        }
        ImPlot::EndPlot();
    }
    ImGui::TextDisabled("%s", st.world.loaded || !st.world.tried ? "click: add   Ctrl+click: insert   drag a point: move   right-click: remove   wheel: zoom" : st.world.msg.c_str());
    ImGui::End();
}

// ---------------------------------------------------------------- the table of points
inline void list_panel(State& st, GcsLink& link, const VehicleState& s, bool ok, const std::vector<plan::Issue>& issues) {
    const gui::Colours& k = gui::col();
    gcsui::place("Waypoints", map_share(), 0.0f, 1.0f, 0.42f);
    const MissionLink& ml = link.mission();
    if (ok && !st.was_ok) st.auto_got = false;
    st.was_ok = ok;
    if (ok && !st.auto_got && s.have_home && ml.total > 0 && st.plan.pts.empty() && ml.phase == MissionLink::Idle) { link.download_mission();  st.auto_got = true; }
    if (ml.download_serial != st.seen_download) {                         // the drone's list has arrived: it becomes our plan
        st.seen_download = ml.download_serial;  st.sel = -1;  st.fit = true;
        std::vector<Waypoint> got = ml.items;
        for (Waypoint& wp : got) if (wp.cmd == DoCmd::None) { double n, e;  to_map(s, wp.lat_deg, wp.lon_deg, n, e);  wp.lat_deg = n;  wp.lon_deg = e; }
        plan::collapse(got, st.plan);
    }
    const bool running = ok && ((s.custom_mode >> 16) & 1);
    if (!ok) ImGui::TextDisabled("no drone connected");
    else if (running) ImGui::TextColored(k.green, "flying: item %d of %d", ml.current + 1, ml.total);
    else ImGui::Text("the drone holds %d item%s", ml.total, ml.total == 1 ? "" : "s");
    if (ml.phase == MissionLink::Uploading) { ImGui::SameLine();  ImGui::TextDisabled("sending..."); }
    else if (ml.phase == MissionLink::Downloading) { ImGui::SameLine();  ImGui::TextDisabled("fetching..."); }
    else if (ml.result_serial > 0) { ImGui::SameLine();  ImGui::TextDisabled("| %s", mission_words(ml.last_result)); }
    int del = -1, from = -1, to = -1;
    if (ImGui::BeginTable("##wp", 7, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_NoSavedSettings, ImVec2(0, std::max(90.0f, ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeightWithSpacing() - 4)))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, 30);
        ImGui::TableSetupColumn("north m", ImGuiTableColumnFlags_WidthFixed, 66);
        ImGui::TableSetupColumn("east m", ImGuiTableColumnFlags_WidthFixed, 66);
        ImGui::TableSetupColumn("height m", ImGuiTableColumnFlags_WidthFixed, 62);
        ImGui::TableSetupColumn("wait s", ImGuiTableColumnFlags_WidthFixed, 48);
        ImGui::TableSetupColumn("leg m", ImGuiTableColumnFlags_WidthFixed, 46);
        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 104);
        ImGui::TableHeadersRow();
        float pn = 0, pe = 0;
        for (size_t i = 0; i < st.plan.pts.size(); ++i) {
            plan::Point& q = st.plan.pts[i];
            bool bad = false;  for (const plan::Issue& is : issues) if (is.bad && is.item == (int)i) bad = true;
            ImGui::TableNextRow();  ImGui::PushID((int)i);
            ImGui::TableSetColumnIndex(0);
            if (bad) ImGui::PushStyleColor(ImGuiCol_Text, k.red);
            char lab[16];  std::snprintf(lab, sizeof lab, "%d%s", (int)i + 1, q.speed > 0 || q.yaw >= 0 || q.release ? "*" : "");
            if (ImGui::Selectable(lab, st.sel == (int)i)) st.sel = (int)i;
            if (bad) ImGui::PopStyleColor();
            float* v[4] = {&q.n, &q.e, &q.h, &q.hold};
            for (int c = 0; c < 4; ++c) {
                ImGui::TableSetColumnIndex(1 + c);  ImGui::SetNextItemWidth(-FLT_MIN);
                ImGui::PushID(c);  ImGui::InputFloat("##v", v[c], 0, 0, c < 2 ? "%.1f" : "%.0f");
                if (ImGui::IsItemActivated()) st.sel = (int)i;
                ImGui::PopID();
            }
            ImGui::TableSetColumnIndex(5);  ImGui::Text("%.0f", std::hypot(q.n - pn, q.e - pe));
            ImGui::TableSetColumnIndex(6);
            if (ImGui::SmallButton("up") && i > 0) { from = (int)i;  to = (int)i - 1; }
            ImGui::SameLine();  if (ImGui::SmallButton("dn") && i + 1 < st.plan.pts.size()) { from = (int)i;  to = (int)i + 1; }
            ImGui::SameLine();  if (ImGui::SmallButton("x")) del = (int)i;
            ImGui::PopID();
            pn = q.n;  pe = q.e;
        }
        ImGui::EndTable();
    }
    if (st.sel >= 0 && st.sel < (int)st.plan.pts.size()) {           // what else this point does (a * in the table)
        plan::Point& q = st.plan.pts[st.sel];
        int yaw = q.yaw < 0 ? -1 : (int)q.yaw;
        ImGui::Text("point %d:", st.sel + 1);
        ImGui::SameLine();  ImGui::SetNextItemWidth(44);  ImGui::InputFloat("speed", &q.speed, 0, 0, "%.0f");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("m/s on the way to this point (0 = leave it as it is)");
        ImGui::SameLine();  ImGui::SetNextItemWidth(44);  if (ImGui::InputInt("face", &yaw, 0, 0)) q.yaw = yaw < 0 ? -1.0f : (float)std::min(yaw, 360);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("turn to this compass direction on arrival (-1 = leave it)");
        ImGui::SameLine();  ImGui::Checkbox("drop load", &q.release);
    } else ImGui::TextDisabled("select a point to give it a speed, a direction or a load release");
    if (del >= 0) { st.plan.pts.erase(st.plan.pts.begin() + del);  st.sel = -1; }
    if (from >= 0) { plan::move_item(st.plan, from, to);  st.sel = to; }
    ImGui::End();
}

// ---------------------------------------------------------------- length, time, fence, checks
inline void checks_panel(State& st, const std::vector<plan::Issue>& issues, const plan::Estimate& est) {
    const gui::Colours& k = gui::col();
    gcsui::place("Checks and fence", map_share(), 0.42f, mid_share(), 1.0f);
    plan::Fence& f = st.plan.fence;
    if (st.plan.pts.empty()) ImGui::TextDisabled("empty: click the map to add points");
    else {
        const int t = (int)(est.time_s + 0.5f);
        ImGui::Text("%d item%s, %.0f m, about %d min %02d s", st.plan.items(), st.plan.items() == 1 ? "" : "s", est.distance_m, t / 60, t % 60);
        ImGui::TextDisabled("furthest %.0f m, highest %.0f m", est.max_range_m, est.max_h);
    }
    ImGui::TextColored(k.amber, "CHECKS");
    if (issues.empty()) { if (!st.plan.pts.empty()) ImGui::TextColored(k.green, "no problems found"); }
    ImGui::PushTextWrapPos(0.0f);
    for (const plan::Issue& is : issues) {
        const std::string who = is.item < 0 ? "plan" : "point " + std::to_string(is.item + 1);
        ImGui::TextColored(is.bad ? k.red : k.amber, "%s: %s", who.c_str(), is.text.c_str());
    }
    ImGui::PopTextWrapPos();
    ImGui::Separator();
    ImGui::SetNextItemWidth(70);  ImGui::InputFloat("speed m/s", &st.speed, 0, 0, "%.1f");
    ImGui::SetNextItemWidth(70);  ImGui::InputFloat("climb m/s", &st.climb, 0, 0, "%.1f");
    ImGui::SetNextItemWidth(70);  ImGui::InputFloat("new point height m", &st.new_h, 0, 0, "%.0f");
    ImGui::Checkbox("land at the last point", &st.plan.land_at_end);
    ImGui::SetNextItemWidth(70);  if (ImGui::InputInt("extra rounds", &st.plan.repeat, 0, 0)) st.plan.repeat = std::clamp(st.plan.repeat, 0, 100);
    if (ImGui::SmallButton("reverse")) plan::reverse(st.plan);
    ImGui::SameLine();  if (ImGui::SmallButton("clear plan")) { st.plan.pts.clear();  st.plan.repeat = 0;  st.sel = -1; }
    ImGui::Separator();
    ImGui::TextColored(k.amber, "FENCE (the drone obeys the shapes)");
    ImGui::Checkbox("circle around the start", &f.circle_on);
    if (f.circle_on) { ImGui::SetNextItemWidth(70);  ImGui::InputFloat("radius m", &f.radius, 0, 0, "%.0f"); }
    ImGui::SetNextItemWidth(70);  ImGui::InputFloat("height limit m", &f.max_height, 0, 0, "%.0f");
    ImGui::Text("polygon: %zu corner%s", f.poly_n.size(), f.poly_n.size() == 1 ? "" : "s");
    ImGui::SameLine();  if (ImGui::SmallButton("remove last") && !f.poly_n.empty()) { f.poly_n.pop_back();  f.poly_e.pop_back(); }
    ImGui::SameLine();  if (ImGui::SmallButton("clear")) { f.poly_n.clear();  f.poly_e.clear(); }
    {   int areas = 0;  for (const plan::Shape& z : f.nogo) areas += z.n.size() >= 3;
        ImGui::Text("no-go areas: %d", areas);  ImGui::SameLine();  if (ImGui::SmallButton("clear##nogo")) f.nogo.clear();
        ImGui::Text("rally points: %zu", st.plan.rally.size());  ImGui::SameLine();  if (ImGui::SmallButton("clear##rally")) st.plan.rally.clear();
    }
    ImGui::TextDisabled("Three corners make a shape. Send also sends shapes and rally points.");
    ImGui::End();
}

// ---------------------------------------------------------------- the drone and the files
inline void drone_panel(State& st, GcsLink& link, const VehicleState& s, bool ok, const std::vector<plan::Issue>& issues) {
    gcsui::place("Drone and files", mid_share(), 0.42f, 1.0f, 1.0f);
    const bool blocked = plan::has_bad(issues) || st.plan.pts.empty() || !s.have_home;
    ImGui::BeginDisabled(!ok);
    ImGui::BeginDisabled(blocked);
    if (ImGui::Button("Send to drone", ImVec2(-FLT_MIN, 28))) send_plan(link, s, st.plan);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) && blocked) ImGui::SetTooltip("%s", st.plan.pts.empty() ? "the plan is empty" : !s.have_home ? "the drone has not said where its start is yet" : "fix the red checks first");
    if (ImGui::Button("Get from drone", ImVec2(-FLT_MIN, 28))) link.download_mission();
    if (ImGui::Button("Clear the drone's list", ImVec2(-FLT_MIN, 28))) link.clear_mission();
    if (ImGui::Button("Start mission", ImVec2(-FLT_MIN, 30))) link.start_mission();
    if (ImGui::Button("Stop (hold position)", ImVec2(-FLT_MIN, 28))) link.hold_position();
    ImGui::BeginDisabled(st.sel < 0 || st.sel >= (int)st.plan.pts.size() || !s.have_home);
    if (ImGui::Button("Fly to the selected point", ImVec2(-FLT_MIN, 28))) {
        const plan::Point& q = st.plan.pts[st.sel];
        double npd, epd;  geo::metres_per_degree(s.home_lat_deg, npd, epd);
        link.go_to(s.home_lat_deg + q.n / npd, s.home_lon_deg + q.e / epd, q.h);
    }
    ImGui::EndDisabled();
    ImGui::EndDisabled();
    ImGui::Separator();
    ImGui::TextColored(gui::col().amber, "FILES (Mission Planner format)");
    ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::InputText("##file", st.file, sizeof st.file);
    if (ImGui::Button("Save", ImVec2(62, 26))) save_file(st, s);
    ImGui::SameLine();  if (ImGui::Button("Load", ImVec2(62, 26))) load_file(st, s);
    ImGui::SameLine();  if (ImGui::Button("KML", ImVec2(62, 26))) {          // the plan as a map file, next to the plan file
        bool known;  const geo::Origin o = drone_origin(s, known);
        std::filesystem::path out(st.file);  out.replace_extension(".kml");  std::error_code ec;
        if (out.has_parent_path()) std::filesystem::create_directories(out.parent_path(), ec);
        st.msg = kml::save(out.string(), kml::mission(st.plan, o, out.stem().string())) ? "wrote " + out.string() + (known ? "" : " (no drone: the start is the simulator's example place)")
                                                                                       : "cannot write " + out.string();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("write the route, fences and rally points as a .kml file for Google Earth");
    if (!st.files_read) read_files(st);
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo("##files", st.files.empty() ? "no files in plans/ yet" : "files in plans/")) {
        for (const std::string& f : st.files) if (ImGui::Selectable(f.c_str())) std::snprintf(st.file, sizeof st.file, "%s", f.c_str());
        ImGui::EndCombo();
    }
    if (!st.msg.empty()) ImGui::TextWrapped("%s", st.msg.c_str());
    ImGui::End();
}

// call this once per frame while the PLAN page is open
inline void plan_page(State& st, GcsLink& link, const VehicleState& s, const History& hist, bool ok) {
    if (!st.world.tried) worldui::reload(st.world);
    std::vector<plan::Issue> issues = plan::check(st.plan);
    if (st.world.loaded && st.world.show) { const std::vector<plan::Issue> w = plan::world_issues(st.plan, st.world.w);  issues.insert(issues.end(), w.begin(), w.end()); }
    if (st.ground.loaded && st.ground.show) {
        bool known_g;  const std::vector<plan::Issue> t = plan::terrain_issues(st.plan, st.ground.g, drone_origin(s, known_g));
        issues.insert(issues.end(), t.begin(), t.end());
    }
    if (airui::active(st.airports)) {
        bool known_a;  const std::vector<plan::Issue> t = plan::airspace_issues(st.plan, st.airports.ap.list, drone_origin(s, known_a));
        issues.insert(issues.end(), t.begin(), t.end());
    }
    const plan::Estimate est = plan::estimate(st.plan, st.speed, st.climb);
    map_panel(st, s, hist, issues);
    list_panel(st, link, s, ok, issues);
    checks_panel(st, issues, est);
    drone_panel(st, link, s, ok, issues);
    patui::panel(st.pat, st.plan, st.sel, st.fit);
}

}  // namespace planui
