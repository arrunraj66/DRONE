// kalman_page.h: the KALMAN page (piece 64f2b). Shows how good the attitude estimate is, against the truth that only the simulator knows:
// the real angle, the angle the flight code is using (your filter when one is flying), the built-in estimator, and the error of each.
// If your filter offers att_debug numbers, its own uncertainty and gyro-bias guesses are drawn too.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
#include "flight.h"
#include "gui.h"
#include "guard.h"
#include "implot.h"

namespace gui {

struct KalPt {                          // one picture, 100 times a second. Index 0 = roll, 1 = pitch, 2 = yaw. Angles in degrees.
    float t = 0;
    float truth[3] = {0, 0, 0}, used[3] = {0, 0, 0}, built[3] = {0, 0, 0};
    float err_used[3] = {0, 0, 0}, err_built[3] = {0, 0, 0};
    float sigma[3] = {0, 0, 0}, bias[3] = {0, 0, 0};       // from att_debug (zero if there is none)
};

struct KalUi {
    int axis = 0;
    int tick = 0;
    bool have_dbg = false;
    std::vector<KalPt> pts;
};

inline float kal_wrap(float a) { while (a > 180) a -= 360;  while (a < -180) a += 360;  return a; }

// Called after every flight tick: keeps every 4th picture.
inline void kal_record(KalUi& u, double t, const Quat& q_truth, Flight& fl) {
    if (!u.pts.empty() && t < u.pts.back().t - 0.5) u.pts.clear();           // the run was restarted
    if ((++u.tick & 3) != 0) return;
    const double r2d = 180.0 / 3.14159265358979;
    const Euler et = to_euler(q_truth), eu = to_euler(fl.attitude()), eb = to_euler(fl.estimator().attitude());
    KalPt p;
    p.t = (float)t;
    const double tr[3] = {et.roll * r2d, et.pitch * r2d, et.yaw * r2d}, us[3] = {eu.roll * r2d, eu.pitch * r2d, eu.yaw * r2d}, bu[3] = {eb.roll * r2d, eb.pitch * r2d, eb.yaw * r2d};
    for (int i = 0; i < 3; ++i) {
        p.truth[i] = (float)tr[i];  p.used[i] = (float)us[i];  p.built[i] = (float)bu[i];
        p.err_used[i] = kal_wrap((float)(us[i] - tr[i]));  p.err_built[i] = kal_wrap((float)(bu[i] - tr[i]));
    }
    double d[8] = {0};
    u.have_dbg = fl.user_att_active() && plug::Sandbox::instance().debug_numbers(d, 8) >= 6;
    for (int i = 0; i < 3; ++i) { p.sigma[i] = u.have_dbg ? (float)d[i] : std::nanf("");  p.bias[i] = u.have_dbg ? (float)d[3 + i] : std::nanf(""); }     // NaN = a gap in the line
    u.pts.push_back(p);
    if (u.pts.size() > 2400) u.pts.erase(u.pts.begin(), u.pts.begin() + 400);
}

namespace detail {
inline ImVec4 kal_grey() { ImVec4 g = col().text;  g.w = 0.55f;  return g; }
inline void kal_plot(const char* title, const KalUi& u, const float* a, const char* na, const float* b, const char* nb, const float* c, const char* nc,
                     double now, double win, double lo, double lim, const char* unit, float height) {
    if (!ImPlot::BeginPlot(title, ImVec2(-FLT_MIN, height), ImPlotFlags_NoMouseText)) return;
    ImPlot::SetupAxes("s", unit, ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
    ImPlot::SetupAxisLimits(ImAxis_X1, std::max(0.0, now - win), std::max(win, now), ImGuiCond_Always);
    ImPlot::SetupAxisLimits(ImAxis_Y1, lo, lim, ImGuiCond_Always);
    ImPlot::SetupLegend(ImPlotLocation_NorthEast, ImPlotLegendFlags_Outside);
    if (!u.pts.empty()) {
        const int n = (int)u.pts.size(), stride = (int)sizeof(KalPt);
        if (c) { ImPlotSpec s;  s.LineColor = kal_grey();  s.LineWeight = 1.6f;  s.Stride = stride;  ImPlot::PlotLine(nc, &u.pts[0].t, c, n, s); }
        if (b) { ImPlotSpec s;  s.LineColor = col().cyan;   s.LineWeight = 2.4f;  s.Stride = stride;  ImPlot::PlotLine(nb, &u.pts[0].t, b, n, s); }
        if (a) { ImPlotSpec s;  s.LineColor = col().amber;  s.LineWeight = 1.8f;  s.Stride = stride;  ImPlot::PlotLine(na, &u.pts[0].t, a, n, s); }
    }
    ImPlot::EndPlot();
}
}  // namespace detail

inline void kalman_panel(KalUi& u, const Flight& fl, double now, float screen_w) {
    const Colours& k = col();
    const float sc = fonts().scale;
    const float width = std::max(520.0f, std::min(900.0f, (screen_w - rail_w()) / sc - 60.0f));
    panel_begin("KALMAN", ImVec2(24, top_margin()), ImVec2(0, 0), width);
    ImGui::TextColored(k.amber, "HOW GOOD IS THE ESTIMATE?");
    ImGui::TextWrapped("The drone only knows its angles from noisy sensors. The simulator also knows the true angles, so here you can see the error of each estimate. "
                       "Write your own filter on the PID page, CODE tab, ATTITUDE FILTER block.");
    ImGui::TextColored(fl.user_att_active() ? k.green : k.amber, "flying with:  %s", fl.user_att_active() ? "YOUR FILTER" : "the built-in estimator (nothing of yours is flying)");
    if (fl.user_fault()) ImGui::TextColored(k.red, "TYPED CODE SWITCHED OFF: %s", fl.user_fault());
    ImGui::RadioButton("roll", &u.axis, 0);  ImGui::SameLine();  ImGui::RadioButton("pitch", &u.axis, 1);  ImGui::SameLine();  ImGui::RadioButton("yaw", &u.axis, 2);
    ImGui::SameLine();
    if (ImGui::Button("clear")) u.pts.clear();
    const int a = std::max(0, std::min(2, u.axis));
    if (u.pts.empty()) { ImGui::TextDisabled("waiting for the first numbers...");  ImGui::End();  return; }
    const KalPt& last = u.pts.back();
    double top = 0, top_err = 0, sum_u = 0, sum_b = 0;  int cnt = 0;
    for (const KalPt& q : u.pts)
        if (q.t >= now - 10) {
            top = std::max(top, (double)std::max(std::fabs(q.truth[a]), std::fabs(q.used[a])));
            top_err = std::max(top_err, (double)std::max(std::fabs(q.err_used[a]), std::fabs(q.err_built[a])));
            sum_u += (double)q.err_used[a] * q.err_used[a];  sum_b += (double)q.err_built[a] * q.err_built[a];  ++cnt;
        }
    detail::kal_plot("angle", u, &u.pts[0].used[a], "flying estimate", &u.pts[0].truth[a], "truth", &u.pts[0].built[a], "built-in", now, 10, -std::max(10.0, 1.15 * top), std::max(10.0, 1.15 * top), "deg", 150 * sc);
    detail::kal_plot("error (estimate minus truth)", u, &u.pts[0].err_used[a], "flying estimate", nullptr, nullptr, &u.pts[0].err_built[a], "built-in", now, 10, -std::max(2.0, 1.15 * top_err), std::max(2.0, 1.15 * top_err), "deg", 130 * sc);
    ImGui::Text("error now:  flying estimate %.2f deg,  built-in %.2f deg", last.err_used[a], last.err_built[a]);
    if (cnt) ImGui::Text("typical error, last 10 s (RMS):  flying estimate %.2f deg,  built-in %.2f deg", std::sqrt(sum_u / cnt), std::sqrt(sum_b / cnt));
    if (u.have_dbg) {
        detail::kal_plot("what your filter thinks of itself", u, &u.pts[0].sigma[a], "its sigma (deg)", nullptr, nullptr, nullptr, nullptr, now, 10, 0.0, std::max(1.0, 1.2 * (double)last.sigma[a]), "deg", 100 * sc);
        ImGui::TextDisabled("gyro bias guess  x %.4f  y %.4f  z %.4f rad/s.  If the error is often bigger than about 2 sigma, the filter is too sure of itself.", last.bias[0], last.bias[1], last.bias[2]);
    } else {
        ImGui::TextDisabled("(your filter gives no att_debug numbers, or the built-in estimator is flying: nothing more to draw)");
    }
    ImGui::End();
}

}  // namespace gui
