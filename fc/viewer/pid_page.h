// pid_page.h: the PID page (piece 56). Two loops keep the drone pointing where you want: the ANGLE loop turns "how far off am I" into
// "how fast should I turn", the RATE loop turns "how far off is my turning speed" into a push on the motors. Here you change their gains
// while it flies, ask for a step (say 10 degrees of roll for 1.5 s) and watch the wanted line and the real line on two graphs.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
#include "flight.h"
#include "gui.h"
#include "implot.h"
#include "profiles.h"
#include "ui_kit.h"
#include "step_metrics.h"

namespace gui {

constexpr double PID_R2D = 180.0 / 3.14159265358979;

struct PidPt {                          // one picture of the loops, 100 times a second. Index 0 = roll, 1 = pitch.
    float t = 0;
    float cmd[2] = {0, 0};              // the angle that was asked for, degrees
    float ang[2] = {0, 0};              // the angle the drone really has, degrees
    float wr[2] = {0, 0};               // the turning rate the angle loop asked for, degrees per second
    float rate[2] = {0, 0};             // the turning rate the drone really has, degrees per second
};

struct PidUi {
    int tab = 0;                        // 0 TUNE, 1 HOW IT WORKS
    int axis = 0;                       // the axis of the next step: 0 roll, 1 pitch
    float step_deg = 10, hold_s = 1.5f;
    bool pending = false, running = false, on = false, was_on = false;
    double t0 = 0;  int run_axis = 0;  double run_deg = 0, run_hold = 0;
    int tick = 0;
    std::vector<PidPt> pts;
    bool have_metrics = false;  StepMetrics metrics;  int m_axis = 0;  double m_deg = 0;
    // gains: what they were at the start (or when a profile was loaded), undo and redo, saved profiles
    profiles::Gains base, drag_start;  bool have_base = false;
    std::vector<profiles::Gains> undo, redo;
    char name[40] = "";  std::vector<std::string> plist;  bool plist_dirty = true;  std::string active;
};

// Called every frame before the flight code runs: while a step is on, it takes over roll or pitch from the keys.
inline void pid_step_command(PidUi& u, double t, double& roll, double& pitch) {
    u.on = false;
    if (u.pending) { u.pending = false;  u.running = true;  u.t0 = t;  u.run_axis = u.axis;  u.run_deg = u.step_deg;  u.run_hold = u.hold_s; }
    if (!u.running) return;
    if (t >= u.t0 + u.run_hold) { u.running = false;  return; }
    u.on = true;
    (u.run_axis == 0 ? roll : pitch) = u.run_deg / PID_R2D;
}

// Called after every flight tick: keeps every 4th picture, and measures the step when it ends.
inline void pid_record(PidUi& u, double t, double roll_cmd, double pitch_cmd, double yaw_cmd, const Quat& q_est, const Quat& q_truth, const Vec3& omega,
                       const AttitudeParams& ap) {
    if (!u.pts.empty() && t < u.pts.back().t - 0.5) { u.pts.clear();  u.running = u.pending = u.was_on = false;  u.have_metrics = false; }   // the run was restarted
    if ((++u.tick & 3) != 0) return;
    const Euler e = to_euler(q_truth);
    const Vec3 wr = AttitudeController(ap).update(q_est, from_euler(roll_cmd, pitch_cmd, yaw_cmd));
    PidPt p;
    p.t = (float)t;
    p.cmd[0] = (float)(roll_cmd * PID_R2D);   p.cmd[1] = (float)(pitch_cmd * PID_R2D);
    p.ang[0] = (float)(e.roll * PID_R2D);     p.ang[1] = (float)(e.pitch * PID_R2D);
    p.wr[0] = (float)(wr.x * PID_R2D);        p.wr[1] = (float)(wr.y * PID_R2D);
    p.rate[0] = (float)(omega.x * PID_R2D);   p.rate[1] = (float)(omega.y * PID_R2D);
    u.pts.push_back(p);
    if (u.pts.size() > 2400) u.pts.erase(u.pts.begin(), u.pts.begin() + 400);
    if (u.was_on && !u.on) {                                         // the step just ended: measure it
        std::vector<double> ts, ys;
        for (const PidPt& q : u.pts)
            if (q.t >= u.t0 && q.t <= u.t0 + u.run_hold) { ts.push_back(q.t - u.t0);  ys.push_back(q.ang[u.run_axis]); }
        u.metrics = step_metrics(ts, ys, u.run_deg);  u.m_axis = u.run_axis;  u.m_deg = u.run_deg;  u.have_metrics = u.metrics.ok;
    }
    u.was_on = u.on;
}

inline bool pid_slider(const char* id, double& v, float lo, float hi, const char* fmt) {
    float f = (float)v;
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (!ImGui::SliderFloat(id, &f, lo, hi, fmt)) return false;
    v = f;
    return true;
}

// The gains. `p` is a copy of the flight code's parameters; returns true when something changed (the caller hands it back).
// An amber bar on a slider means "different from the base" (the gains at the start, or the profile last loaded).
// Right-click a slider to put that one gain back. UNDO and REDO step through your edits.
inline bool pid_tune_panel(PidUi& u, Params& p) {
    const Colours& k = col();
    bool ch = false;
    using profiles::Gains;
    if (!u.have_base) { u.base = Gains{p.rate, p.att};  u.have_base = true; }
    auto now = [&] { return Gains{p.rate, p.att}; };
    auto put = [&](const Gains& g) { p.rate = g.rate;  p.att = g.att;  ch = true; };
    auto remember = [&](const Gains& before) { u.undo.push_back(before);  if (u.undo.size() > 100) u.undo.erase(u.undo.begin());  u.redo.clear(); };
    // one gain: the slider, the changed-marker, right-click to restore. `twin` follows it (pitch follows roll).
    auto sl = [&](const char* id, double& v, float lo, float hi, const char* fmt, double base, double* twin = nullptr) {
        const Gains before = now();
        bool c = pid_slider(id, v, lo, hi, fmt);
        if (ImGui::IsItemActivated()) u.drag_start = before;
        if (ImGui::IsItemDeactivatedAfterEdit()) remember(u.drag_start);
        const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
        const bool differs = std::fabs(v - base) > 1e-9;
        if (differs) ImGui::GetWindowDrawList()->AddRectFilled(a, ImVec2(a.x + 3 * fonts().scale, b.y), ImGui::GetColorU32(k.amber));
        if (ImGui::IsItemHovered() && differs) ImGui::SetTooltip("base value %.3f   (right-click: put it back)", base);
        if (ImGui::IsItemClicked(ImGuiMouseButton_Right) && differs) { remember(before);  v = base;  c = true; }
        if (c && twin) *twin = v;
        if (c) ch = true;
    };
    panel_begin("PID", ImVec2(24, top_margin()), ImVec2(0, 0), 400);
    ImGui::TextColored(k.amber, "STEP TEST");
    ImGui::RadioButton("roll", &u.axis, 0);  ImGui::SameLine();  ImGui::RadioButton("pitch", &u.axis, 1);
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::SliderFloat("##sd", &u.step_deg, 2, 30, "step  %.0f degrees");
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::SliderFloat("##sh", &u.hold_s, 0.5f, 3.0f, "hold it for  %.1f s");
    if (ImGui::Button(u.running ? "running..." : "Run the step", ImVec2(150 * fonts().scale, 0)) && !u.running) u.pending = true;
    ImGui::SameLine();
    if (ImGui::Button("Reset gains")) { remember(now());  put(Gains{});  }
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("SPACE puts the drone back to hover 3 m up. Your keys are ignored while a step runs.");
    ImGui::Separator();
    ImGui::TextColored(k.amber, "ANGLE LOOP");
    ImGui::TextDisabled("wanted turning rate = P x angle error");
    sl("##aP", p.att.roll_angle_p, 0.5f, 20, "roll and pitch angle P  %.1f", u.base.att.roll_angle_p, &p.att.pitch_angle_p);
    sl("##ayp", p.att.yaw_angle_p, 0.5f, 10, "yaw angle P  %.1f", u.base.att.yaw_angle_p);
    ImGui::Separator();
    ImGui::TextColored(k.amber, "RATE LOOP");
    ImGui::TextDisabled("push = P x rate error + I x the error added up");
    sl("##rP", p.rate.roll_rate_p, 0, 0.2f, "roll and pitch rate P  %.3f", u.base.rate.roll_rate_p, &p.rate.pitch_rate_p);
    sl("##rI", p.rate.roll_rate_i, 0, 0.4f, "roll and pitch rate I  %.3f", u.base.rate.roll_rate_i, &p.rate.pitch_rate_i);
    sl("##ryp", p.rate.yaw_rate_p, 0, 0.8f, "yaw rate P  %.3f", u.base.rate.yaw_rate_p);
    sl("##ryi", p.rate.yaw_rate_i, 0, 0.8f, "yaw rate I  %.3f", u.base.rate.yaw_rate_i);
    sl("##ril", p.rate.i_limit, 0.01f, 0.4f, "I limit  %.2f", u.base.rate.i_limit);
    ImGui::PopTextWrapPos();
    ImGui::End();
    // the second panel: undo / redo and the saved profiles
    const ImVec2 DS = ImGui::GetIO().DisplaySize;
    panel_begin("GAIN PROFILES", ImVec2(DS.x - 24, DS.y - 84 * fonts().scale), ImVec2(1, 1), 400);
    // undo / redo
    ImGui::BeginDisabled(u.undo.empty());
    if (ImGui::Button("Undo")) { u.redo.push_back(now());  const Gains g = u.undo.back();  u.undo.pop_back();  put(g); }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(u.redo.empty());
    if (ImGui::Button("Redo")) { u.undo.push_back(now());  const Gains g = u.redo.back();  u.redo.pop_back();  put(g); }
    ImGui::EndDisabled();
    ImGui::SameLine();
    const bool dirty = !profiles::same(now(), u.base);
    if (dirty) { ImGui::TextColored(k.amber, "changed from %s", u.active.empty() ? "the start" : u.active.c_str()); }
    else ImGui::TextDisabled("same as %s", u.active.empty() ? "the start" : u.active.c_str());
    ImGui::Separator();
    // profiles
    if (u.plist_dirty) { u.plist = profiles::list();  u.plist_dirty = false; }
    ImGui::SetNextItemWidth(220 * fonts().scale);
    ImGui::InputTextWithHint("##pname", "name for these gains", u.name, sizeof u.name);
    ImGui::SameLine();
    if (ImGui::Button("Save")) {
        const std::string n = profiles::clean_name(u.name);
        if (n.empty()) toast("Type a name first (letters, digits, - and _)", Level::Warn);
        else if (profiles::save(n, now())) { u.base = now();  u.active = n;  u.plist_dirty = true;  toast("Saved profile " + n, Level::Ok); }
        else toast("Could not save the profile", Level::Error);
    }
    if (u.plist.empty()) ImGui::TextDisabled("no saved profiles yet");
    ImGui::BeginChild("##plist", ImVec2(-FLT_MIN, std::min(3.0f, (float)std::max<size_t>(1, u.plist.size())) * 30 * fonts().scale));
    for (const std::string& n : u.plist) {
        ImGui::PushID(n.c_str());
        const bool on = n == u.active;
        if (ImGui::Selectable(n.c_str(), on, 0, ImVec2(220 * fonts().scale, 0))) {
            Gains g = now();
            if (profiles::load(n, g)) { remember(now());  put(g);  u.base = g;  u.active = n;  toast("Loaded profile " + n, Level::Info); }
            else toast("Could not read profile " + n, Level::Error);
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Delete")) { profiles::remove(n);  u.plist_dirty = true;  if (u.active == n) u.active.clear();  toast("Deleted profile " + n, Level::Info); }
        ImGui::PopID();
    }
    ImGui::EndChild();
    ImGui::End();
    return ch;
}
inline void pid_plot(const char* title, const PidUi& u, const float* want, const float* real, double now, double win, double lim, const char* unit,
                     const char* name_want, const char* name_real, float height) {
    if (!ImPlot::BeginPlot(title, ImVec2(-FLT_MIN, height), ImPlotFlags_NoMouseText)) return;
    ImPlot::SetupAxes("s", unit, ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
    ImPlot::SetupAxisLimits(ImAxis_X1, std::max(0.0, now - win), std::max(win, now), ImGuiCond_Always);
    ImPlot::SetupAxisLimits(ImAxis_Y1, -lim, lim, ImGuiCond_Always);
    ImPlot::SetupLegend(ImPlotLocation_NorthEast, ImPlotLegendFlags_Outside);
    if (!u.pts.empty()) {
        const int n = (int)u.pts.size(), stride = (int)sizeof(PidPt);
        ImPlotSpec a;  a.LineColor = col().amber;  a.LineWeight = 1.8f;  a.Stride = stride;
        ImPlotSpec b;  b.LineColor = col().cyan;   b.LineWeight = 2.4f;  b.Stride = stride;
        ImPlot::PlotLine(name_want, &u.pts[0].t, want, n, a);
        ImPlot::PlotLine(name_real, &u.pts[0].t, real, n, b);
    }
    ImPlot::EndPlot();
}

// the picture: two graphs and the numbers of the last step
inline void pid_response_panel(PidUi& u, double now, float screen_w, float left_w = 400) {
    const Colours& k = col();
    const float sc = fonts().scale;
    const float width = std::max(420.0f, std::min(640.0f, (screen_w - rail_w()) / sc - left_w - 90.0f));
    panel_begin("RESPONSE", ImVec2(screen_w - 24, top_margin()), ImVec2(1, 0), width);
    const int a = u.axis & 1;
    ImGui::TextColored(k.amber, "%s", a == 0 ? "ROLL" : "PITCH");
    ImGui::SameLine();
    ImGui::TextDisabled("amber = what the loop wanted,  cyan = what the drone did");
    // the graphs shrink on a short window so the GAIN PROFILES panel under them still fits
    const float ph = std::max(110.0f * sc, std::min(190.0f * sc, (ImGui::GetIO().DisplaySize.y - 442.0f * sc) / 2));
    const double step = std::max(2.0, (double)u.step_deg);
    double top_ang = 0, top_rate = 0;                                  // the biggest numbers in the last 8 s, so a wild response is not cut off
    for (const PidPt& q : u.pts)
        if (q.t >= now - 8) {
            top_ang = std::max(top_ang, (double)std::max(std::fabs(q.cmd[a]), std::fabs(q.ang[a])));
            top_rate = std::max(top_rate, (double)std::max(std::fabs(q.wr[a]), std::fabs(q.rate[a])));
        }
    if (!u.pts.empty()) {
        pid_plot("angle", u, &u.pts[0].cmd[a], &u.pts[0].ang[a], now, 8, std::max({12.0, 1.5 * step, 1.15 * top_ang}), "deg", "asked", "real", ph);
        pid_plot("turning rate", u, &u.pts[0].wr[a], &u.pts[0].rate[a], now, 8, std::max({60.0, 6.0 * step, 1.15 * top_rate}), "deg/s", "wanted", "real", ph);
    } else {
        ImGui::TextDisabled("waiting for the first numbers...");
    }
    ImGui::Separator();
    if (u.have_metrics) {
        const StepMetrics& m = u.metrics;
        ImGui::TextColored(k.amber, "LAST STEP:  %.0f degrees of %s", u.m_deg, u.m_axis == 0 ? "roll" : "pitch");
        if (m.rise_s >= 0) ImGui::Text("rise time     %.2f s      (10 to 90 percent of the way)", m.rise_s);
        else ImGui::TextColored(k.red, "rise time     never got there");
        ImGui::TextColored(m.overshoot_pct > 15 ? k.red : m.overshoot_pct > 5 ? k.amber : k.green, "overshoot     %.0f %%      (how far past the target)", m.overshoot_pct);
        if (m.settle_s >= 0) ImGui::Text("settled in    %.2f s      (stays within 5 percent)", m.settle_s);
        else ImGui::TextColored(k.red, "settled in    not within the step");
        ImGui::Text("ends off by   %.2f deg", m.final_err);
    } else {
        ImGui::TextDisabled("press Run the step: the numbers appear here when it ends");
    }
    ImGui::End();
}

// ---- HOW IT WORKS: the loop as boxes, with the live numbers of the chosen axis ----
inline void pid_box(ImDrawList* dl, ImVec2 p, float w, float h, const char* title, const char* line, ImU32 edge) {
    const float sc = fonts().scale;
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), IM_COL32(4, 22, 30, 220));
    dl->AddRect(p, ImVec2(p.x + w, p.y + h), edge, 0, 0, 1.5f);
    dl->AddText(ImVec2(p.x + 8 * sc, p.y + 4 * sc), IM_COL32(255, 181, 51, 255), title);
    dl->AddText(ImVec2(p.x + 8 * sc, p.y + 4 * sc + ImGui::GetTextLineHeight() + 2 * sc), IM_COL32(210, 240, 250, 255), line);
}

inline void pid_how_panel(PidUi& u, const Params& p) {
    const Colours& k = col();
    const float sc = fonts().scale;
    panel_begin("HOW IT WORKS", ImVec2(24, top_margin()), ImVec2(0, 0), 400);
    const int a = u.axis & 1;
    PidPt last;
    if (!u.pts.empty()) last = u.pts.back();
    const double gp = a == 0 ? p.att.roll_angle_p : p.att.pitch_angle_p;
    const double rp = a == 0 ? p.rate.roll_rate_p : p.rate.pitch_rate_p, ri = a == 0 ? p.rate.roll_rate_i : p.rate.pitch_rate_i;
    ImGui::TextDisabled("numbers shown for %s, right now", a == 0 ? "roll" : "pitch");
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImU32 cy = IM_COL32(64, 242, 255, 255), dim = IM_COL32(90, 140, 150, 255);
    const float w = ImGui::GetContentRegionAvail().x, bh = 42 * sc, gap = 20 * sc;
    ImVec2 o = ImGui::GetCursorScreenPos();
    char l1[96], l2[96], l3[96], l4[96];
    std::snprintf(l1, sizeof l1, "asked %+.1f deg   real %+.1f deg", last.cmd[a], last.ang[a]);
    std::snprintf(l2, sizeof l2, "wanted rate = %.1f x error %+.1f = %+.0f deg/s", gp, last.cmd[a] - last.ang[a], last.wr[a]);
    std::snprintf(l3, sizeof l3, "push = %.3f x %+.0f + I(%.3f) over time", rp, last.wr[a] - last.rate[a], ri);
    std::snprintf(l4, sizeof l4, "gyro says %+.0f deg/s turning", last.rate[a]);
    const char* title[5] = {"1  YOU ASK", "2  ANGLE LOOP (P)", "3  RATE LOOP (P and I)", "4  MIXER and 4 MOTORS", "5  THE DRONE TURNS"};
    const char* line[5] = {l1, l2, l3, "roll, pitch, yaw pushes -> motor speeds", l4};
    const char* arrow[4] = {"angle error", "wanted turning rate", "push (roll, pitch, yaw)", "thrust"};
    for (int i = 0; i < 5; ++i) {
        const ImVec2 bp(o.x, o.y + i * (bh + gap));
        pid_box(dl, bp, w, bh, title[i], line[i], i == 1 || i == 2 ? cy : dim);
        if (i < 4) {
            const float x = o.x + 24 * sc, y0 = bp.y + bh, y1 = y0 + gap;
            dl->AddLine(ImVec2(x, y0), ImVec2(x, y1), cy, 1.5f);
            dl->AddTriangleFilled(ImVec2(x - 4 * sc, y1 - 6 * sc), ImVec2(x + 4 * sc, y1 - 6 * sc), ImVec2(x, y1), cy);
            dl->AddText(ImVec2(x + 12 * sc, y0 + 4 * sc), IM_COL32(130, 190, 200, 255), arrow[i]);
        }
    }
    const float total = 5 * bh + 4 * gap;
    ImGui::Dummy(ImVec2(w, total + 6 * sc));
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("Every 2.5 ms what the drone really did (box 5) is compared with what was wanted (boxes 2 and 3). The gap is the error; a loop is the rule that turns an error into a push.");
    ImGui::TextColored(k.amber, "P");  ImGui::SameLine();
    ImGui::TextDisabled("pushes in proportion to the error now. Too small: slow. Too big: overshoot and shaking.");
    ImGui::TextColored(k.amber, "I");  ImGui::SameLine();
    ImGui::TextDisabled("adds up an error that lasts, so a steady pull (a heavy side, wind) is cancelled.");
    ImGui::TextColored(k.amber, "try");  ImGui::SameLine();
    ImGui::TextDisabled("TUNE tab: run 10 degrees, set the angle P to 12, run again. Then cut the rate P to a third.");
    ImGui::PopTextWrapPos();
    ImGui::End();
}

}  // namespace gui
