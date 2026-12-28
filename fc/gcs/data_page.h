// data_page.h: the DATA page of the ground station (piece M2). Moved out of gcs.cpp and made to fit small windows:
//   a bar of big numbers on top ("Now"), then the instruments, the controls and the messages, then two graphs with pickers
//   (choose which two signals each graph shows, and how many seconds).  When the panel is short the compass strip and text lines drop away.
#pragma once
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "gcs_shell.h"
#include "instruments.h"
#include "geo.h"

namespace dataui {

struct Signal { const char* name;  const char* unit;  int field;  double min_span; };                  // field: which History vector, see series()
inline const std::vector<float>& series(const History& h, int field) {
    switch (field) {
        case 0: return h.alt;    case 1: return h.climb;  case 2: return h.speed;  case 3: return h.roll;  case 4: return h.pitch;
        case 5: return h.volts;  case 6: return h.amps;   case 7: return h.pn;     default: return h.pe;
    }
}
inline const Signal* signals(int& n) {
    static const Signal t[] = {
        {"height", "m", 0, 2},       {"climb", "m/s", 1, 1},   {"ground speed", "m/s", 2, 2},
        {"roll", "deg", 3, 10},     {"pitch", "deg", 4, 10},  {"battery", "V", 5, 1},
        {"current", "A", 6, 2},     {"north", "m", 7, 5},        {"east", "m", 8, 5}};
    n = (int)(sizeof t / sizeof t[0]);
    return t;
}

struct State {
    float takeoff_h = 5.0f;  bool force = false;  float goto_n = 20.0f, goto_e = 0.0f;
    int pick[2][2] = {{0, 1}, {3, 4}};            // graph 0 and 1: which two signals (index into signals())
    int secs_i = 1;                               // 0: 10 s, 1: 30 s, 2: 60 s
    float click_n = 0, click_e = 0;               // the map tab: where the right click was
    bool home_moved = false;  float home_n = 0, home_e = 0;
};

inline void signal_combo(const char* id, int& sel, float w) {
    int n;  const Signal* sg = signals(n);
    sel = std::max(0, std::min(n - 1, sel));
    ImGui::SetNextItemWidth(w);
    if (ImGui::BeginCombo(id, sg[sel].name)) {
        for (int i = 0; i < n; ++i) if (ImGui::Selectable(sg[i].name, i == sel)) sel = i;
        ImGui::EndCombo();
    }
}

inline void graph(State& st, int k, const History& hist, double now, double secs, float w) {
    int n;  const Signal* sg = signals(n);
    ImGui::PushID(k);
    ImGui::BeginGroup();
    const float cw = (w - ImGui::GetStyle().ItemSpacing.x) / 2;
    signal_combo("##a", st.pick[k][0], cw);  ImGui::SameLine();  signal_combo("##b", st.pick[k][1], cw);
    const double t1 = std::max(secs, now), t0 = t1 - secs;
    const Signal &ga = sg[st.pick[k][0]], &gb = sg[st.pick[k][1]];
    double lo, hi;  fit_y(hist.t, t0, series(hist, ga.field), series(hist, gb.field), std::max(ga.min_span, gb.min_span), lo, hi);
    if (ImPlot::BeginPlot("##plot", ImVec2(w, -FLT_MIN), ImPlotFlags_NoMouseText)) {
        ImPlot::SetupAxes("s", nullptr, ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
        ImPlot::SetupAxisLimits(ImAxis_X1, t0, t1, ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, lo, hi, ImGuiCond_Always);
        ImPlot::SetupLegend(ImPlotLocation_NorthWest);
        for (int j = 0; j < 2; ++j) {
            const Signal& g = sg[st.pick[k][j]];  const std::vector<float>& v = series(hist, g.field);
            const std::string label = std::string(g.name) + " (" + g.unit + ")##" + std::to_string(j);
            const int cnt = (int)std::min(hist.t.size(), v.size());
            if (cnt > 0) ImPlot::PlotLine(label.c_str(), hist.t.data(), v.data(), cnt);
        }
        ImPlot::EndPlot();
    }
    ImGui::EndGroup();
    ImGui::PopID();
}

inline void quick_tile(const char* label, const char* value, float scale, ImU32 col = IM_COL32(220, 230, 240, 255)) {
    ImGui::TableNextColumn();
    ImGui::TextDisabled("%s", label);
    ImGui::SetWindowFontScale(scale);
    ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(col), "%s", value);
    ImGui::SetWindowFontScale(1.0f);
}

// a small map: the start, home, the drone and its track. Right click: fly there, or make it home.
inline void map_tab(State& st, GcsLink& link, const VehicleState& s, const History& hist, bool ok) {
    double npd = 1, epd = 1, dn = 0, de = 0;
    if (s.have_home) { geo::metres_per_degree(s.home_lat_deg, npd, epd);  dn = (s.lat_deg - s.home_lat_deg) * npd;  de = (s.lon_deg - s.home_lon_deg) * epd; }
    if (ImPlot::BeginPlot("##datamap", ImVec2(-1, -1), ImPlotFlags_Equal | ImPlotFlags_NoMenus | ImPlotFlags_NoLegend | ImPlotFlags_NoMouseText)) {
        ImPlot::SetupAxes(nullptr, nullptr, ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
        ImPlot::SetupAxisLimits(ImAxis_X1, -40, 40, ImGuiCond_Once);  ImPlot::SetupAxisLimits(ImAxis_Y1, -40, 40, ImGuiCond_Once);
        if (!hist.t.empty()) ImPlot::PlotLine("track", hist.pe.data(), hist.pn.data(), (int)hist.t.size());
        const double zero = 0, hx = st.home_moved ? st.home_e : 0, hy = st.home_moved ? st.home_n : 0;
        ImPlot::PlotScatter("start", &zero, &zero, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Square, ImPlotProp_MarkerSize, 5.0f));
        ImPlot::PlotText("home", hx, hy, ImVec2(0, 14));
        ImPlot::PlotScatter("home", &hx, &hy, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Up, ImPlotProp_MarkerSize, 7.0f));
        if (s.have_home) ImPlot::PlotScatter("drone", &de, &dn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Diamond, ImPlotProp_MarkerSize, 9.0f));
        if (ImPlot::IsPlotHovered() && ImGui::IsMouseClicked(1) && ok && s.have_home) {
            const ImPlotPoint m = ImPlot::GetPlotMousePos();
            st.click_n = (float)m.y;  st.click_e = (float)m.x;  ImGui::OpenPopup("##here");
        }
        if (ImGui::BeginPopup("##here")) {
            ImGui::TextDisabled("north %.0f  east %.0f", st.click_n, st.click_e);
            const double lat = s.home_lat_deg + st.click_n / npd, lon = s.home_lon_deg + st.click_e / epd;
            if (ImGui::Selectable("Fly here")) link.go_to(lat, lon);
            if (ImGui::Selectable("Set home here")) { link.set_home(lat, lon);  st.home_moved = true;  st.home_n = st.click_n;  st.home_e = st.click_e; }
            ImGui::EndPopup();
        }
        ImPlot::EndPlot();
    }
}

inline void data_page(State& st, GcsLink& link, const VehicleState& s, const History& hist, bool ok, double now) {
    const float sc = gui::fonts().scale;
    const float H = ImGui::GetIO().DisplaySize.y - 6 * sc - gui::top_margin();
    const bool compact = H < 560 * sc;                               // a short window: smaller numbers, more room for the graphs
    const float qf = std::min(0.3f, (compact ? 78.0f : 92.0f) * sc / H);        // the bar of big numbers: a fixed height in pixels
    const float mid = compact ? 0.5f : 0.58f, ns = compact ? 1.2f : 1.5f;

    // ---------------- the bar of big numbers ----------------
    gcsui::place("Now", 0.0f, 0.0f, 1.0f, qf, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar);
    if (ImGui::BeginTable("##q", 6, ImGuiTableFlags_SizingStretchSame)) {
        char b[48];
        std::snprintf(b, sizeof b, ok ? "%.1f m" : "-", s.rel_alt_m);                         quick_tile("height", b, ns);
        std::snprintf(b, sizeof b, ok ? "%+.1f m/s" : "-", -s.vd);                            quick_tile("climb", b, ns);
        std::snprintf(b, sizeof b, ok ? "%.1f m/s" : "-", std::sqrt(s.vn * s.vn + s.ve * s.ve));  quick_tile("ground speed", b, ns);
        std::snprintf(b, sizeof b, ok ? "%03.0f deg" : "-", s.heading_deg);                   quick_tile("heading", b, ns);
        std::snprintf(b, sizeof b, ok && s.volts > 0 ? "%.1f V" : "-", s.volts);              quick_tile("battery", b, ns);
        const std::string lab = ok ? std::string("mode: ") + GcsLink::mode_name(s.custom_mode) : std::string("state");
        quick_tile(lab.c_str(), ok ? (s.armed ? "ARMED" : "disarmed") : "-", ns, s.armed && ok ? IM_COL32(255, 170, 40, 255) : IM_COL32(120, 220, 160, 255));
        ImGui::EndTable();
    }
    ImGui::End();

    // ---------------- instruments ----------------
    gcsui::place("Instruments", 0.0f, qf, 0.42f, mid);
    {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 o = ImGui::GetCursorScreenPos(), av = ImGui::GetContentRegionAvail();
        const float lh = ImGui::GetTextLineHeightWithSpacing();
        const bool compass = av.y > 250 * sc, text = av.y > 150 * sc;
        const float hh = std::max(60.0f, std::min(av.y - (compass ? 64.0f * sc : 0.0f) - (text ? 2 * lh + 8 : 0.0f) - 22 * sc, 320.0f));
        const float hw = std::max(120.0f, std::min(av.x - 150.0f, 420.0f));
        value_tape(dl, ImVec2(o.x, o.y), ImVec2(86, hh), s.rel_alt_m, 12.0f, 0.5f, "m");
        horizon(dl, ImVec2(o.x + 96, o.y), ImVec2(hw, hh), ok ? s.roll : 0, ok ? s.pitch : 0);
        centre_bar(dl, ImVec2(o.x + 96 + hw + 10, o.y), ImVec2(30, hh), -s.vd, 3.0f, IM_COL32(60, 190, 130, 255));
        dl->AddText(ImVec2(o.x + 96 + hw + 6, o.y + hh + 4), IM_COL32(150, 155, 165, 255), "climb");
        float used = hh + 22 * sc;
        if (compass) { compass_tape(dl, ImVec2(o.x + 96, o.y + hh + 30), ImVec2(hw, 34), s.heading_deg);  used = hh + 74 * sc; }
        ImGui::Dummy(ImVec2(0, used));
        if (text) {
            ImGui::Text("roll %+.1f   pitch %+.1f   heading %03.0f deg", s.roll * 180 / PI_F, s.pitch * 180 / PI_F, s.heading_deg);
            ImGui::TextDisabled("%.6f, %.6f", s.lat_deg, s.lon_deg);
        }
    }
    ImGui::End();

    // ---------------- controls ----------------
    gcsui::place("Controls", 0.42f, qf, 0.72f, mid);
    {
        const float full = -FLT_MIN, half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2;
        ImGui::BeginDisabled(!ok);
        if (ImGui::Button(s.armed ? "Disarm" : "Arm", ImVec2(half, 34))) { if (s.armed) link.disarm(st.force); else link.arm(); }
        ImGui::SameLine();  ImGui::Checkbox("force", &st.force);
        ImGui::SetNextItemWidth(full);
        ImGui::SliderFloat("##h", &st.takeoff_h, 1.0f, 50.0f, "take off to %.0f m");
        if (ImGui::Button("Take off", ImVec2(half, 34))) link.takeoff(st.takeoff_h);
        ImGui::SameLine();
        if (ImGui::Button("Land", ImVec2(half, 34))) link.land();
        if (ImGui::Button("Hold position", ImVec2(half, 30))) link.hold_position();
        ImGui::SameLine();  if (ImGui::Button("Return home", ImVec2(half, 30))) link.return_home();
        ImGui::SetNextItemWidth(std::max(80.0f, half));  ImGui::InputFloat("north m", &st.goto_n, 1.0f, 10.0f, "%.0f");
        ImGui::SetNextItemWidth(std::max(80.0f, half));  ImGui::InputFloat("east m", &st.goto_e, 1.0f, 10.0f, "%.0f");
        if (ImGui::Button("Release load", ImVec2(half, 30))) link.release_load();
        ImGui::SameLine();
        if (ImGui::Button("Fly to that spot", ImVec2(half, 30)) && s.have_home) {
            // (0, 0) is the drone's own start; the command carries a latitude and longitude, like every MAVLink ground station
            double npd, epd;  geo::metres_per_degree(s.home_lat_deg, npd, epd);
            link.go_to(s.home_lat_deg + st.goto_n / npd, s.home_lon_deg + st.goto_e / epd);
        }
        ImGui::EndDisabled();
        ImGui::Separator();
        const AckEntry& a = link.last_ack();
        if (a.serial > 0) ImGui::TextWrapped("last answer: %s: %s", command_words(a.command), ack_words(a.result));
        else ImGui::TextDisabled("no commands sent yet");
        ImGui::TextDisabled("force: disarm even in the air");
    }
    ImGui::End();

    // ---------------- messages ----------------
    gcsui::place("Map and messages", 0.72f, qf, 1.0f, mid);
    if (ImGui::BeginTabBar("##mm")) {
        if (ImGui::BeginTabItem("Map")) { map_tab(st, link, s, hist, ok);  ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Messages")) {
            ImGui::BeginChild("##log");
            for (auto& l : link.log()) ImGui::TextWrapped("%s", l.c_str());
            if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 5) ImGui::SetScrollHereY(1.0f);
            ImGui::EndChild();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::End();

    // ---------------- graphs ----------------
    gcsui::place("Graphs", 0.0f, mid, 1.0f, 1.0f);
    {
        static const char* secs_name[3] = {"10 s", "30 s", "60 s"};  static const double secs_val[3] = {10, 30, 60};
        ImGui::SetNextItemWidth(90);
        if (ImGui::BeginCombo("last", secs_name[st.secs_i])) {
            for (int i = 0; i < 3; ++i) if (ImGui::Selectable(secs_name[i], i == st.secs_i)) st.secs_i = i;
            ImGui::EndCombo();
        }
        const float w = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2;
        graph(st, 0, hist, now, secs_val[st.secs_i], w);  ImGui::SameLine();  graph(st, 1, hist, now, secs_val[st.secs_i], w);
    }
    ImGui::End();
}

}  // namespace dataui
