// sensor_panel.h: live sensor readings for the SETUP page (piece M7b, graphs and several sensors in M7c): for each IMU a level bubble and two
// graphs (acceleration and turn rate, last 10 s), whether the IMUs agree, the compasses, the barometers, GPS, vibration, which sensors the
// board trusts, and the radio channels. The numbers come from MAVLink messages (see libs/sensor_view.h).
#pragma once
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <string>
#include "sensor_view.h"
#include "mav_gcs.h"
#include "gcs_shell.h"

namespace sensorui {

struct State {
    sensorview::Trace imu_trace[3], baro_trace[3];
};

inline void head_line(const sensorview::Reading& r) {
    if (!r.have) { ImGui::TextDisabled("no data yet");  return; }
    ImGui::TextDisabled("from %s, %.1f s ago", r.source.c_str(), r.age_s);
    if (r.age_s > 2.0) { ImGui::SameLine();  ImGui::TextColored(gui::col().amber, "STALE"); }
}
inline bool begin(const char* title, const sensorview::Reading& r) {
    if (!ImGui::CollapsingHeader(title, ImGuiTreeNodeFlags_DefaultOpen)) return false;
    head_line(r);
    return r.have;
}
inline void row3(const char* label, const char* unit, double a, double b, double c, const char* fmt = "%+8.3f") {
    char x[32], y[32], z[32];  std::snprintf(x, sizeof x, fmt, a);  std::snprintf(y, sizeof y, fmt, b);  std::snprintf(z, sizeof z, fmt, c);
    ImGui::TextDisabled("%-14s", label);  ImGui::SameLine();  ImGui::Text("x %s   y %s   z %s  %s", x, y, z, unit);
}

// a level bubble: the dot sits in the middle when the IMU feels gravity straight down its z axis; the ring is 10 degrees
inline void bubble(double roll_deg, double pitch_deg, float size) {
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImGui::Dummy(ImVec2(size, size));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 c(p.x + size * 0.5f, p.y + size * 0.5f);
    const float R = size * 0.46f;
    const ImU32 line = ImGui::ColorConvertFloat4ToU32(gui::col().cyan_dim), hot = ImGui::ColorConvertFloat4ToU32(gui::col().cyan);
    dl->AddCircleFilled(c, R, IM_COL32(5, 20, 28, 255), 40);
    dl->AddCircle(c, R, line, 40, 1.5f);
    dl->AddCircle(c, R * 0.5f, line, 32, 1.0f);                                                // 10 degrees
    dl->AddLine(ImVec2(c.x - R, c.y), ImVec2(c.x + R, c.y), line);  dl->AddLine(ImVec2(c.x, c.y - R), ImVec2(c.x, c.y + R), line);
    const float k = R * 0.5f / 10.0f;                                                          // pixels per degree
    float dx = (float)roll_deg * k, dy = (float)-pitch_deg * k;                                // nose up moves the dot up
    const float d = std::sqrt(dx * dx + dy * dy);  if (d > R * 0.92f) { dx *= R * 0.92f / d;  dy *= R * 0.92f / d; }
    dl->AddCircleFilled(ImVec2(c.x + dx, c.y + dy), size * 0.07f, hot, 16);
}

inline void plot3(const char* id, const sensorview::Trace& t, int first, const char* unit, float w, float h, double span) {
    if (!ImPlot::BeginPlot(id, ImVec2(w, h), ImPlotFlags_NoMouseText | ImPlotFlags_NoTitle | ImPlotFlags_NoLegend)) return;
    const double t1 = t.t.empty() ? 10.0 : t.t.back(), t0 = t1 - t.window_s;
    ImPlot::SetupAxes(nullptr, unit, ImPlotAxisFlags_NoTickLabels | ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
    ImPlot::SetupAxisLimits(ImAxis_X1, t0, t1, ImGuiCond_Always);
    double lo = -span, hi = span;                                                               // the axis grows if the values leave it
    for (int k = 0; k < 3; ++k) for (double x : t.v[first + k]) { lo = std::min(lo, x);  hi = std::max(hi, x); }
    ImPlot::SetupAxisLimits(ImAxis_Y1, lo, hi, ImGuiCond_Always);
    static const char* ax[3] = {"x", "y", "z"};
    for (int k = 0; k < 3; ++k) if (!t.t.empty()) ImPlot::PlotLine(ax[k], t.t.data(), t.v[first + k].data(), (int)t.t.size());
    ImPlot::EndPlot();
}

inline void imu_block(State& st, int i, const sensorview::Imu& m, const sensorview::Mag& mg, double now_s) {
    ImGui::PushID(i);
    char title[64];  std::snprintf(title, sizeof title, "IMU %d: accelerometer, gyro and compass", i + 1);
    if (ImGui::CollapsingHeader(title, ImGuiTreeNodeFlags_DefaultOpen)) {
        head_line(m);
        if (m.have) {
            const double vals[6] = {m.ax, m.ay, m.az, m.gx, m.gy, m.gz};
            st.imu_trace[i].add(now_s, m.stamp_us, vals);
            double roll, pitch;  sensorview::tilt_deg(m, roll, pitch);
            const float w = ImGui::GetContentRegionAvail().x, bs = 96.0f * gui::fonts().scale, pw = std::max(120.0f, (w - bs - 24.0f) / 2);
            ImGui::BeginGroup();  bubble(roll, pitch, bs);  ImGui::TextDisabled("tilt from gravity");  ImGui::Text("r %+.1f  p %+.1f", roll, pitch);  ImGui::EndGroup();
            ImGui::SameLine();
            ImGui::BeginGroup();  ImGui::TextDisabled("acceleration, m/s^2");  plot3("##a", st.imu_trace[i], 0, "", pw, 96.0f * gui::fonts().scale, 12.0);  ImGui::EndGroup();
            ImGui::SameLine();
            ImGui::BeginGroup();  ImGui::TextDisabled("turn rate, deg/s");  plot3("##g", st.imu_trace[i], 3, "", pw, 96.0f * gui::fonts().scale, 5.0);  ImGui::EndGroup();
            ImGui::TextDisabled("graph colours: x blue, y orange, z green");
            row3("acceleration", "m/s^2", m.ax, m.ay, m.az);
            row3("turn rate", "deg/s", m.gx, m.gy, m.gz);
            if (m.temp_ok) ImGui::Text("temperature %.1f C", m.temp_c);
            ImGui::TextColored(gui::col().cyan, "%s", sensorview::accel_verdict(m));
            if (mg.have) { ImGui::Text("compass %+.1f %+.1f %+.1f uT, strength %.1f uT", mg.x, mg.y, mg.z, mg.magnitude());  ImGui::TextColored(gui::col().cyan, "%s", sensorview::mag_verdict(mg)); }
        }
    }
    ImGui::PopID();
}

inline void panel(State& st, GcsLink& link, bool ok, uint64_t now_us, double now_s) {
    ImGui::BeginDisabled(!ok);
    if (ImGui::Button("Ask the board for sensor data")) link.request_sensor_streams();
    ImGui::EndDisabled();
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::TextWrapped("Our simulator sends these by itself. An ArduPilot board sends them only when asked, and this program asks by itself when it connects. "
                       "A Cube has three IMUs and two barometers: each is shown on its own.");
    ImGui::PopStyleColor();
    const sensorview::Sensors s = sensorview::read(link.msg_stats(), now_us);
    if (!s.imus[0].have && !s.baros[0].have && !s.gps.have && !s.have_status) ImGui::TextWrapped("Nothing has arrived yet. Check the link on the LINK page, then press the button.");
    const sensorview::Agreement ag = sensorview::agreement(s.imus);
    ImGui::TextColored(ag.n < 2 ? gui::col().text : ag.agree ? gui::col().green : gui::col().red, "%d IMU%s reporting: %s", ag.n, ag.n == 1 ? "" : "s", sensorview::agreement_text(ag));
    if (ag.n >= 2) ImGui::TextDisabled("biggest gap between two IMUs: %.2f m/s^2 and %.2f deg/s", ag.accel_gap, ag.gyro_gap);
    for (int i = 0; i < 3; ++i) if (s.imus[i].have || i == 0) imu_block(st, i, s.imus[i], s.mags[i], now_s);
    if (ImGui::CollapsingHeader("Barometers", ImGuiTreeNodeFlags_DefaultOpen)) {
        int n = 0;
        for (int i = 0; i < 3; ++i) {
            const sensorview::Baro& b = s.baros[i];  if (!b.have) continue;  ++n;
            ImGui::Text("barometer %d: %.2f hPa%s", i + 1, b.hpa, b.temp_ok && b.temp_c != 0 ? (" , " + std::to_string((int)std::lround(b.temp_c)) + " C").c_str() : "");
            ImGui::SameLine();  head_line(b);
            const double vals[6] = {b.hpa, 0, 0, 0, 0, 0};
            st.baro_trace[i].add(now_s, b.stamp_us, vals);
            const sensorview::Trace& t = st.baro_trace[i];
            if (!t.t.empty() && ImPlot::BeginPlot((std::string("##b") + std::to_string(i)).c_str(), ImVec2(-1, 60.0f * gui::fonts().scale), ImPlotFlags_NoMouseText | ImPlotFlags_NoTitle | ImPlotFlags_NoLegend)) {
                ImPlot::SetupAxes(nullptr, nullptr, ImPlotAxisFlags_NoTickLabels, ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_NoTickLabels);
                ImPlot::SetupAxisLimits(ImAxis_X1, t.t.back() - t.window_s, t.t.back(), ImGuiCond_Always);
                ImPlot::PlotLine("hPa", t.t.data(), t.v[0].data(), (int)t.t.size());
                ImPlot::EndPlot();
            }
        }
        if (n == 0) ImGui::TextDisabled("no data yet");
        else { if (n >= 2) ImGui::Text("gap between barometers: %.2f hPa (1 hPa is about 8 m of height)", sensorview::baro_gap(s.baros));  ImGui::TextColored(gui::col().cyan, "%s", sensorview::baro_verdict(s.baros[0])); }
    }
    if (begin("GPS", s.gps)) {
        ImGui::Text("%s, %d satellites", sensorview::fix_name(s.gps.fix), s.gps.sats);
        if (s.gps.hdop > 0) ImGui::Text("hdop %.2f (below 2 is good)", s.gps.hdop);
        if (s.gps.fix >= 2) ImGui::Text("lat %.7f   lon %.7f   alt %.1f m above sea level", s.gps.lat, s.gps.lon, s.gps.alt_m);
    }
    if (begin("Vibration", s.vib)) {
        row3("shaking", "m/s^2", s.vib.x, s.vib.y, s.vib.z, "%8.1f");
        ImGui::Text("accelerometer clipping: %ld  %ld  %ld", s.vib.clip[0], s.vib.clip[1], s.vib.clip[2]);
        ImGui::TextColored(gui::col().cyan, "%s", sensorview::vib_verdict(s.vib));
    }
    if (ImGui::CollapsingHeader("Which sensors the board trusts", ImGuiTreeNodeFlags_DefaultOpen)) {
        if (!s.have_status) ImGui::TextDisabled("no status message yet");
        for (const auto& h : s.health) {
            ImGui::TextColored(!h.enabled ? gui::col().text : h.healthy ? gui::col().green : gui::col().red, "%-18s %s", h.name, !h.enabled ? "present, not used" : h.healthy ? "healthy" : "NOT healthy");
        }
    }
    if (begin("Radio", s.rc)) {
        for (int i = 0; i < 8; ++i) {
            const float f = std::min(1.0f, std::max(0.0f, (s.rc.ch[i] - 1000) / 1000.0f));
            char t[24];  std::snprintf(t, sizeof t, "%d", s.rc.ch[i]);
            ImGui::Text("ch %d", i + 1);  ImGui::SameLine(70);  ImGui::ProgressBar(f, ImVec2(220, 0), t);
        }
        if (s.rc.rssi >= 0 && s.rc.rssi < 255) ImGui::Text("signal strength %d of 254", s.rc.rssi);
    }
}

}  // namespace sensorui
