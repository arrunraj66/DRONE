# tools/batch2_part4.py: changes for batch 2 (data only; tools/batch2.py applies them)
H = []
H.append(('libs/plan.h', r'''    ImportResult r;  std::istringstream in(text);  std::string line;  int lineno = 0;  bool header = false, first_row = true;
    auto note = [&](int ln, const std::string& t) { r.notes.push_back("line " + std::to_string(ln) + ": " + t); };
''', r'''    ImportResult r;  std::istringstream in(text);  std::string line;  int lineno = 0;  bool header = false, first_row = true;
    float next_speed = 0;
    auto note = [&](int ln, const std::string& t) { r.notes.push_back("line " + std::to_string(ln) + ": " + t); };
'''))
H.append(('libs/plan.h', r'''            Point q;  q.n = (float)(std::round(v.x * 10) / 10);  q.e = (float)(std::round(v.y * 10) / 10);  q.hold = (float)std::max(0.0, f[4]);
            if (frame == 0) q.h = (float)(alt - origin.alt_m);
''', r'''            Point q;  q.n = (float)(std::round(v.x * 10) / 10);  q.e = (float)(std::round(v.y * 10) / 10);  q.hold = (float)std::max(0.0, f[4]);
            q.speed = next_speed;  next_speed = 0;
            if (frame == 0) q.h = (float)(alt - origin.alt_m);
'''))
H.append(('libs/plan.h', r'''            r.plan.land_at_end = true;
        } else if (cmd == 22) note(lineno, "take off item skipped (use the Take off button)");
        else note(lineno, "command " + std::to_string(cmd) + " is not supported, skipped");
''', r'''            r.plan.land_at_end = true;
        } else if (cmd == wire::DO_CHANGE_SPEED) next_speed = (float)std::clamp(f[5], 0.5, 15.0);
        else if (cmd == wire::CONDITION_YAW && !r.plan.pts.empty()) r.plan.pts.back().yaw = (float)std::clamp(f[4], 0.0, 360.0);
        else if (cmd == wire::DO_GRIPPER && f[5] == 0 && !r.plan.pts.empty()) r.plan.pts.back().release = true;
        else if (cmd == wire::DO_JUMP) {
            r.plan.repeat = (int)std::clamp(f[5], 0.0, 100.0);
            if (f[4] > 1) note(lineno, "a jump to the middle of the list: read as repeating the whole list");
        }
        else if (cmd == 22) note(lineno, "take off item skipped (use the Take off button)");
        else note(lineno, "command " + std::to_string(cmd) + " is not supported, skipped");
'''))
H.append(('gcs/plan_page.h', r'''    if (!r.ok) { st.msg = r.error;  return; }
    st.plan.pts = r.plan.pts;  st.plan.land_at_end = r.plan.land_at_end;  st.sel = -1;  st.fit = true;
    st.msg = "loaded " + std::to_string(st.plan.items()) + " items";
''', r'''    if (!r.ok) { st.msg = r.error;  return; }
    st.plan.pts = r.plan.pts;  st.plan.land_at_end = r.plan.land_at_end;  st.plan.repeat = r.plan.repeat;  st.sel = -1;  st.fit = true;
    st.msg = "loaded " + std::to_string(st.plan.items()) + " items";
'''))
H.append(('gcs/plan_page.h', r'''    double npd, epd;  geo::metres_per_degree(s.home_lat_deg, npd, epd);
    std::vector<Waypoint> out;
    for (const plan::Point& q : p.pts) {
        Waypoint wp;  wp.lat_deg = s.home_lat_deg + q.n / npd;  wp.lon_deg = s.home_lon_deg + q.e / epd;
        wp.height_m = std::clamp(q.h, 0.5f, 100.0f);  wp.hold_s = std::max(0.0f, q.hold);  out.push_back(wp);
    }
    if (p.land_at_end && !out.empty()) { Waypoint wp = out.back();  wp.land = true;  wp.hold_s = 0;  out.push_back(wp); }
    link.upload_mission(out);
}
''', r'''    double npd, epd;  geo::metres_per_degree(s.home_lat_deg, npd, epd);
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
'''))
H.append(('gcs/plan_page.h', r'''    gcsui::place("Map", 0.0f, 0.0f, map_share(), 1.0f);
    ImGui::TextUnformatted("a click on the map adds:");  ImGui::SameLine();
''', r'''    gcsui::place("Map", 0.0f, 0.0f, map_share(), 1.0f);
    plan::Fence& pf = st.plan.fence;
    ImGui::TextUnformatted("a click on the map adds:");  ImGui::SameLine();
'''))
H.append(('gcs/plan_page.h', r'''    if (ImGui::Button("patterns...")) { st.pat.open = !st.pat.open;  st.tool = st.pat.open ? 2 : 0; }
    tileui::toolbar(st.tiles);
''', r'''    if (ImGui::Button("patterns...")) { st.pat.open = !st.pat.open;  st.tool = st.pat.open ? 2 : 0; }
    ImGui::RadioButton("a no-go corner", &st.tool, 3);  ImGui::SameLine();
    ImGui::RadioButton("a rally point", &st.tool, 4);  ImGui::SameLine();
    if (ImGui::Button("next area") && !pf.nogo.empty() && !pf.nogo.back().n.empty()) pf.nogo.push_back({});
    tileui::toolbar(st.tiles);
'''))
H.append(('gcs/plan_page.h', r'''    if (tgt) to_map(s, s.target_lat_deg, s.target_lon_deg, tn, te);
    plan::Fence& pf = st.plan.fence;
    double span = 15.0;                                                    // what the view must hold (never closer than 15 m across)
''', r'''    if (tgt) to_map(s, s.target_lat_deg, s.target_lon_deg, tn, te);
    double span = 15.0;                                                    // what the view must hold (never closer than 15 m across)
'''))
H.append(('gcs/plan_page.h', r'''    for (size_t i = 0; i < pf.poly_n.size(); ++i) grow(pf.poly_n[i], pf.poly_e[i]);
    if (pf.circle_on) span = std::max(span, pf.radius * 1.15);
''', r'''    for (size_t i = 0; i < pf.poly_n.size(); ++i) grow(pf.poly_n[i], pf.poly_e[i]);
    for (const plan::Shape& z : pf.nogo) for (size_t i = 0; i < z.n.size(); ++i) grow(z.n[i], z.e[i]);
    for (const plan::Spot& q : st.plan.rally) grow(q.n, q.e);
    if (pf.circle_on) span = std::max(span, pf.radius * 1.15);
'''))
H.append(('gcs/plan_page.h', r'''        patui::draw(st.pat);
        const double zx = 0, zy = 0;
''', r'''        patui::draw(st.pat);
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
'''))
H.append(('gcs/plan_page.h', r'''                } else if (st.tool == 1) { pf.poly_n.push_back(mn);  pf.poly_e.push_back(me); }
                else { st.pat.sn.push_back(mn);  st.pat.se.push_back(me); }
            }
''', r'''                } else if (st.tool == 1) { pf.poly_n.push_back(mn);  pf.poly_e.push_back(me); }
                else if (st.tool == 2) { st.pat.sn.push_back(mn);  st.pat.se.push_back(me); }
                else if (st.tool == 3) { if (pf.nogo.empty()) pf.nogo.push_back({});  pf.nogo.back().n.push_back(mn);  pf.nogo.back().e.push_back(me); }
                else st.plan.rally.push_back({mn, me});
            }
'''))
H.append(('gcs/plan_page.h', r'''            else if (st.tool == 2) patui::remove_near(st.pat, mn, me, reach);
            else { const int i = nearest_corner(pf, mn, me, reach);  if (i >= 0) { pf.poly_n.erase(pf.poly_n.begin() + i);  pf.poly_e.erase(pf.poly_e.begin() + i); } }
''', r'''            else if (st.tool == 2) patui::remove_near(st.pat, mn, me, reach);
            else if (st.tool == 3) {
                for (plan::Shape& a : pf.nogo) for (size_t i = 0; i < a.n.size(); ++i)
                    if (std::hypot(a.n[i] - mn, a.e[i] - me) <= reach) { a.n.erase(a.n.begin() + i);  a.e.erase(a.e.begin() + i);  break; }
            } else if (st.tool == 4) {
                for (size_t i = 0; i < st.plan.rally.size(); ++i) if (std::hypot(st.plan.rally[i].n - mn, st.plan.rally[i].e - me) <= reach) { st.plan.rally.erase(st.plan.rally.begin() + i);  break; }
            }
            else { const int i = nearest_corner(pf, mn, me, reach);  if (i >= 0) { pf.poly_n.erase(pf.poly_n.begin() + i);  pf.poly_e.erase(pf.poly_e.begin() + i); } }
'''))
H.append(('gcs/plan_page.h', r'''    if (ml.download_serial != st.seen_download) {                         // the drone's list has arrived: it becomes our plan
        st.seen_download = ml.download_serial;  st.plan.pts.clear();  st.plan.land_at_end = false;  st.sel = -1;  st.fit = true;
        for (const Waypoint& wp : ml.items) {
            double n, e;  to_map(s, wp.lat_deg, wp.lon_deg, n, e);
            if (wp.land) { st.plan.land_at_end = true;  continue; }
            plan::Point q;  q.n = r1(n);  q.e = r1(e);  q.h = wp.height_m;  q.hold = wp.hold_s;  st.plan.pts.push_back(q);
        }
    }
''', r'''    if (ml.download_serial != st.seen_download) {                         // the drone's list has arrived: it becomes our plan
        st.seen_download = ml.download_serial;  st.sel = -1;  st.fit = true;
        std::vector<Waypoint> got = ml.items;
        for (Waypoint& wp : got) if (wp.cmd == DoCmd::None) { double n, e;  to_map(s, wp.lat_deg, wp.lon_deg, n, e);  wp.lat_deg = n;  wp.lon_deg = e; }
        plan::collapse(got, st.plan);
    }
'''))
H.append(('gcs/plan_page.h', r'''    int del = -1, from = -1, to = -1;
    if (ImGui::BeginTable("##wp", 7, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_NoSavedSettings, ImVec2(0, std::max(100.0f, ImGui::GetContentRegionAvail().y - 4)))) {
        ImGui::TableSetupScrollFreeze(0, 1);
''', r'''    int del = -1, from = -1, to = -1;
    if (ImGui::BeginTable("##wp", 7, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_NoSavedSettings, ImVec2(0, std::max(90.0f, ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeightWithSpacing() - 4)))) {
        ImGui::TableSetupScrollFreeze(0, 1);
'''))
H.append(('gcs/plan_page.h', r'''            if (bad) ImGui::PushStyleColor(ImGuiCol_Text, k.red);
            char lab[16];  std::snprintf(lab, sizeof lab, "%d", (int)i + 1);
            if (ImGui::Selectable(lab, st.sel == (int)i)) st.sel = (int)i;
''', r'''            if (bad) ImGui::PushStyleColor(ImGuiCol_Text, k.red);
            char lab[16];  std::snprintf(lab, sizeof lab, "%d%s", (int)i + 1, q.speed > 0 || q.yaw >= 0 || q.release ? "*" : "");
            if (ImGui::Selectable(lab, st.sel == (int)i)) st.sel = (int)i;
'''))
H.append(('gcs/plan_page.h', r'''    }
    if (del >= 0) { st.plan.pts.erase(st.plan.pts.begin() + del);  st.sel = -1; }
''', r'''    }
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
'''))
H.append(('gcs/plan_page.h', r'''    ImGui::Checkbox("land at the last point", &st.plan.land_at_end);
    if (ImGui::SmallButton("reverse")) plan::reverse(st.plan);
    ImGui::SameLine();  if (ImGui::SmallButton("clear plan")) { st.plan.pts.clear();  st.sel = -1; }
    ImGui::Separator();
    ImGui::TextColored(k.amber, "FENCE (checked here)");
    ImGui::Checkbox("circle around the start", &f.circle_on);
''', r'''    ImGui::Checkbox("land at the last point", &st.plan.land_at_end);
    ImGui::SetNextItemWidth(70);  if (ImGui::InputInt("extra rounds", &st.plan.repeat, 0, 0)) st.plan.repeat = std::clamp(st.plan.repeat, 0, 100);
    if (ImGui::SmallButton("reverse")) plan::reverse(st.plan);
    ImGui::SameLine();  if (ImGui::SmallButton("clear plan")) { st.plan.pts.clear();  st.plan.repeat = 0;  st.sel = -1; }
    ImGui::Separator();
    ImGui::TextColored(k.amber, "FENCE (the drone obeys the shapes)");
    ImGui::Checkbox("circle around the start", &f.circle_on);
'''))
H.append(('gcs/plan_page.h', r'''    ImGui::SameLine();  if (ImGui::SmallButton("clear")) { f.poly_n.clear();  f.poly_e.clear(); }
    ImGui::TextDisabled("choose 'a fence corner' above the map, then click. Three corners make a polygon.");
    ImGui::End();
''', r'''    ImGui::SameLine();  if (ImGui::SmallButton("clear")) { f.poly_n.clear();  f.poly_e.clear(); }
    {   int areas = 0;  for (const plan::Shape& z : f.nogo) areas += z.n.size() >= 3;
        ImGui::Text("no-go areas: %d", areas);  ImGui::SameLine();  if (ImGui::SmallButton("clear##nogo")) f.nogo.clear();
        ImGui::Text("rally points: %zu", st.plan.rally.size());  ImGui::SameLine();  if (ImGui::SmallButton("clear##rally")) st.plan.rally.clear();
    }
    ImGui::TextDisabled("Three corners make a shape. Send also sends shapes and rally points.");
    ImGui::End();
'''))
H.append(('gcs/data_page.h', r'''#include "instruments.h"

''', r'''#include "instruments.h"
#include "geo.h"

'''))
H.append(('gcs/data_page.h', r'''    int secs_i = 1;                               // 0: 10 s, 1: 30 s, 2: 60 s
};
''', r'''    int secs_i = 1;                               // 0: 10 s, 1: 30 s, 2: 60 s
    float click_n = 0, click_e = 0;               // the map tab: where the right click was
    bool home_moved = false;  float home_n = 0, home_e = 0;
};
'''))
