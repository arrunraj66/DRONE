// logs_page.h: the LOGS page of the ground station (piece M8): record what the drone reports to a .csv file, list the files in the "logs" folder,
// open one, see two of its signals as graphs, and a table with the lowest, highest and average of every column.
#pragma once
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <string>
#include <vector>
#include "tlog.h"
#include "mav_gcs.h"
#include "gcs_shell.h"

namespace logsui {

struct State {
    tlog::Recorder rec;
    std::string dir = "logs", status, loaded;
    std::vector<std::string> files;  double files_at = -100;
    tlog::Log log;
    int pick[2] = {4, 1};                                // which two columns the graphs show: height and roll to begin with
};

inline tlog::Sample sample_of(const VehicleState& s) {
    tlog::Sample x;
    x.roll_deg = s.roll * 57.29578;  x.pitch_deg = s.pitch * 57.29578;  x.yaw_deg = s.yaw * 57.29578;
    x.height_m = s.rel_alt_m;  x.climb_mps = -s.vd;  x.speed_mps = std::hypot((double)s.vn, (double)s.ve);
    x.volts = s.volts;  x.amps = s.amps;  x.batt_pct = s.remaining_pct;  x.lat_deg = s.lat_deg;  x.lon_deg = s.lon_deg;  x.armed = s.armed ? 1 : 0;
    return x;
}

// call every frame, whatever page is showing: recording goes on in the background
inline void tick(State& st, const VehicleState& s, bool ok, double now) {
    if (st.rec.recording() && ok && s.seen) st.rec.add(now, sample_of(s));
}

inline std::string new_name(const std::string& dir) {
    char b[48];  const std::time_t t = std::time(nullptr);
    std::strftime(b, sizeof b, "flight_%Y%m%d_%H%M%S.csv", std::localtime(&t));
    return dir + "/" + b;
}

inline void recorder_panel(State& st, bool ok, double now) {
    if (st.rec.recording()) {
        ImGui::TextColored(gui::col().red, "RECORDING");
        ImGui::TextWrapped("%s", st.rec.path().c_str());
        ImGui::Text("%ld rows", st.rec.rows());
        if (!ok) ImGui::TextColored(gui::col().amber, "no link: nothing is written until it returns");
        if (ImGui::Button("Stop recording")) { st.rec.stop();  st.status = "saved " + st.rec.path();  st.files_at = -100; }
    } else {
        ImGui::TextDisabled("Not recording.");
        ImGui::TextWrapped("A reading is written 10 times a second: angles, height, speeds, battery and position. Recording goes on while you look at other pages.");
        ImGui::BeginDisabled(!ok);
        if (ImGui::Button("Start recording")) {
            const std::string path = new_name(st.dir);
            if (st.rec.start(path, now)) st.status = "recording to " + path;
            else st.status = "cannot create " + path + " (is the folder writable?)";
        }
        ImGui::EndDisabled();
        if (!ok) ImGui::TextDisabled("needs a link to the drone");
    }
    if (!st.status.empty()) { ImGui::Spacing();  ImGui::TextWrapped("%s", st.status.c_str()); }
}

inline void files_panel(State& st, double now) {
    if (now - st.files_at > 2.0) { st.files = tlog::list_logs(st.dir);  st.files_at = now; }
    ImGui::TextDisabled("folder: %s  (%zu files)", st.dir.c_str(), st.files.size());
    ImGui::BeginChild("##files");
    for (const std::string& f : st.files) {
        const bool cur = st.rec.recording() && st.rec.path() == st.dir + "/" + f;
        if (ImGui::Selectable((f + (cur ? "   (recording)" : "")).c_str(), st.loaded == f)) {
            st.log = tlog::load(st.dir + "/" + f);  st.loaded = f;
        }
    }
    if (st.files.empty()) ImGui::TextDisabled("no logs yet: press Start recording");
    ImGui::EndChild();
}

inline void col_combo(const char* id, int& pick, float w) {
    ImGui::SetNextItemWidth(w);
    if (ImGui::BeginCombo(id, tlog::col_name(pick))) {
        for (int i = 1; i < tlog::N_COLS; ++i) if (ImGui::Selectable(tlog::col_name(i), i == pick)) pick = i;
        ImGui::EndCombo();
    }
}

inline void log_panel(State& st) {
    if (st.loaded.empty()) { ImGui::TextDisabled("choose a file on the left to open it");  return; }
    const tlog::Log& lg = st.log;
    if (!lg.ok) { ImGui::TextColored(gui::col().red, "%s: %s", st.loaded.c_str(), lg.error.c_str());  return; }
    ImGui::TextColored(gui::col().cyan, "%s", st.loaded.c_str());
    ImGui::SameLine();  ImGui::TextDisabled("%zu rows, %.1f s%s", lg.rows.size(), lg.duration(), lg.bad_lines ? (", " + std::to_string(lg.bad_lines) + " damaged lines skipped").c_str() : "");
    if (lg.rows.size() < 2) { ImGui::TextDisabled("too short to draw");  return; }
    const float half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2;
    col_combo("##g0", st.pick[0], half);  ImGui::SameLine();  col_combo("##g1", st.pick[1], half);
    const std::vector<double> t = lg.column(0);
    const float ph = std::max(120.0f, ImGui::GetContentRegionAvail().y * 0.5f);
    for (int k = 0; k < 2; ++k) {
        const std::vector<double> y = lg.column(st.pick[k]);
        if (ImPlot::BeginPlot((std::string("##p") + std::to_string(k)).c_str(), ImVec2(-1, ph * 0.5f - 4), ImPlotFlags_NoMouseText | ImPlotFlags_NoTitle)) {
            ImPlot::SetupAxes("s", nullptr, ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlot::PlotLine(tlog::col_name(st.pick[k]), t.data(), y.data(), (int)t.size());
            ImPlot::EndPlot();
        }
    }
    if (ImGui::BeginTable("##stats", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("column");  ImGui::TableSetupColumn("lowest");  ImGui::TableSetupColumn("highest");  ImGui::TableSetupColumn("average");
        ImGui::TableHeadersRow();
        for (int c = 1; c < tlog::N_COLS; ++c) {
            const tlog::Stats s = tlog::stats(lg.column(c));
            ImGui::TableNextRow();  ImGui::TableNextColumn();  ImGui::TextUnformatted(tlog::col_name(c));
            ImGui::TableNextColumn();  ImGui::Text("%.3f", s.lo);  ImGui::TableNextColumn();  ImGui::Text("%.3f", s.hi);  ImGui::TableNextColumn();  ImGui::Text("%.3f", s.mean);
        }
        ImGui::EndTable();
    }
}

inline void logs_page(State& st, const VehicleState&, bool ok, double now) {
    gcsui::place("Recorder", 0.0f, 0.0f, 0.32f, 0.38f);   recorder_panel(st, ok, now);   ImGui::End();
    gcsui::place("Log files", 0.0f, 0.38f, 0.32f, 1.0f);  files_panel(st, now);           ImGui::End();
    gcsui::place("Log", 0.32f, 0.0f, 1.0f, 1.0f);         log_panel(st);                  ImGui::End();
}

}  // namespace logsui
