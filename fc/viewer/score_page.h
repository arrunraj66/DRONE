// score_page.h: the SCORE tab of the PID page (piece 64e2). One button runs the three graded tests (libs/score.h) for the built-in loops
// and for your typed code, and shows the numbers side by side with pass or fail, plus both responses on one graph.
#pragma once
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include "gui.h"
#include "implot.h"
#include "score.h"
#include "user_code.h"

namespace gui {

struct ScoreUi {
    bool have = false, typed_flying = false;
    score::One ref, typed;
    score::Verdict vref, vtyp;
    score::Limits limits;
    int graph = 0;                   // 0 = the step, 1 = the kick
    double seconds = 0;
};

namespace detail {
inline std::string num(double v, const char* fmt, bool never = false) { if (never) return "never"; char b[48];  std::snprintf(b, sizeof b, fmt, v);  return b; }
inline void score_row(const char* name, const std::string& a, const std::string& b) {
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0);  ImGui::TextDisabled("%s", name);
    ImGui::TableSetColumnIndex(1);  ImGui::TextUnformatted(a.c_str());
    ImGui::TableSetColumnIndex(2);  ImGui::TextUnformatted(b.c_str());
}
inline void score_head(const char* name, bool a_ok, bool b_ok, bool have_typed) {
    const Colours& k = col();
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0);  ImGui::TextColored(k.amber, "%s", name);
    ImGui::TableSetColumnIndex(1);  ImGui::TextColored(a_ok ? k.green : k.red, "%s", a_ok ? "PASS" : "FAIL");
    ImGui::TableSetColumnIndex(2);
    if (have_typed) ImGui::TextColored(b_ok ? k.green : k.red, "%s", b_ok ? "PASS" : "FAIL"); else ImGui::TextDisabled("-");
}
}  // namespace detail

// Returns true after a run: the caller hands the live flight code its hooks again (the typed loops' memory was used by the tests).
inline bool score_panel(ScoreUi& s, usercode::Editor& ed, const QuadParams& qp, const RunSetup& rs, const SensorParams& imu, const Params& live, float screen_w) {
    const Colours& k = col();
    const float sc = fonts().scale;
    bool ran = false;
    panel_begin("SCORE", ImVec2(24, top_margin()), ImVec2(0, 0), 560);
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("Three fixed tests, run for the built-in loops (with the gains on the TUNE tab) and for your typed code. They run in a copy of the drone, not the one you see.");
    if (ImGui::Button("SCORE IT", ImVec2(150 * sc, 0))) {
        RunSetup clean = rs, noisy = rs;  clean.sensors = SensorParams{};  noisy.sensors = imu;
        const auto t0 = std::chrono::steady_clock::now();
        const Flight::UserHooks h = ed.hooks<Flight::UserHooks>();
        s.typed_flying = h.rate_update || h.angle_update;
        s.ref = score::evaluate(qp, clean, noisy, live, nullptr);
        s.typed = score::evaluate(qp, clean, noisy, live, s.typed_flying ? &h : nullptr, [&] { ed.apply(); });
        ed.apply();                                      // clears any fault the tests left behind
        s.vref = score::judge(s.ref, s.ref, s.limits);  s.vtyp = score::judge(s.typed, s.ref, s.limits);
        s.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        s.have = true;  ran = true;
    }
    if (s.have) {
        ImGui::SameLine();  ImGui::TextDisabled("took %.2f s", s.seconds);
        if (!s.typed_flying) ImGui::TextColored(k.amber, "No typed code is flying (build one on the CODE tab), so the right column is the built-in loops again.");
        if (ImGui::BeginTable("##score", 3, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("");  ImGui::TableSetupColumn("built-in");  ImGui::TableSetupColumn("your code");
            ImGui::TableHeadersRow();
            const score::One &a = s.ref, &b = s.typed;
            detail::score_head("STEP  10 deg of roll", s.vref.step, s.vtyp.step, true);
            detail::score_row("rise time", detail::num(a.step.rise_s, "%.2f s", a.step.rise_s < 0), detail::num(b.step.rise_s, "%.2f s", b.step.rise_s < 0));
            detail::score_row("overshoot", detail::num(a.step.overshoot_pct, "%.1f %%"), detail::num(b.step.overshoot_pct, "%.1f %%"));
            detail::score_row("settled in", detail::num(a.step.settle_s, "%.2f s", a.step.settle_s < 0), detail::num(b.step.settle_s, "%.2f s", b.step.settle_s < 0));
            detail::score_row("ends off by", detail::num(a.step.final_err, "%.2f deg"), detail::num(b.step.final_err, "%.2f deg"));
            detail::score_head("KICK  2 rad/s tap", s.vref.kick, s.vtyp.kick, true);
            detail::score_row("biggest tilt", detail::num(a.kick_peak_deg, "%.1f deg"), detail::num(b.kick_peak_deg, "%.1f deg"));
            detail::score_row("back within 1 deg", detail::num(a.kick_back_s, "%.2f s", a.kick_back_s < 0), detail::num(b.kick_back_s, "%.2f s", b.kick_back_s < 0));
            detail::score_head("NOISE  5 s hover", s.vref.noise, s.vtyp.noise, true);
            detail::score_row("tilt wobble (RMS)", detail::num(a.noise_rms_deg, "%.2f deg"), detail::num(b.noise_rms_deg, "%.2f deg"));
            detail::score_row("motor twitch", detail::num(a.noise_jitter, "%.5f"), detail::num(b.noise_jitter, "%.5f"));
            ImGui::EndTable();
        }
        const char* names[3] = {"STEP", "KICK", "NOISE"};
        for (int i = 0; i < 3; ++i)
            if (!s.typed.fault[i].empty()) ImGui::TextColored(k.red, "%s: typed code was switched off: %s", names[i], s.typed.fault[i].c_str());
        if (!s.typed.finite) ImGui::TextColored(k.red, "the drone's numbers blew up in your run");
        const score::Limits& L = s.limits;
        ImGui::TextDisabled("Pass limits (my own rules of thumb): STEP overshoot <= %.0f %%, settled <= %.1f s, ends within %.1f deg. KICK tilt <= %.0f deg, back in <= %.1f s. "
                            "NOISE tilt <= %.1f deg, twitch <= %.0f x the built-in's. A fault is always a fail.", L.overshoot_pct, L.settle_s, L.final_err_deg, L.kick_peak_deg, L.kick_back_s,
                            L.noise_rms_deg, L.jitter_times);
        ImGui::TextDisabled("The tilt wobble in NOISE is mostly the estimator, not the loops; a loop that does nothing passes NOISE but fails STEP and KICK.");
    } else {
        ImGui::TextDisabled("press SCORE IT");
    }
    ImGui::PopTextWrapPos();
    ImGui::End();

    if (s.have) {                                       // both responses on one graph
        panel_begin("COMPARE", ImVec2(screen_w - 24, top_margin()), ImVec2(1, 0), std::max(420.0f, std::min(640.0f, (screen_w - rail_w()) / sc - 560.0f - 90.0f)));
        ImGui::RadioButton("step", &s.graph, 0);  ImGui::SameLine();  ImGui::RadioButton("kick", &s.graph, 1);
        ImGui::SameLine();  ImGui::TextDisabled("amber asked, grey built-in, cyan yours");
        const score::Series& A = s.graph == 0 ? s.ref.step_tr : s.ref.kick_tr;
        const score::Series& B = s.graph == 0 ? s.typed.step_tr : s.typed.kick_tr;
        if (ImPlot::BeginPlot(s.graph == 0 ? "roll angle: 10 degree step" : "roll angle: after the kick", ImVec2(-FLT_MIN, 320 * sc), ImPlotFlags_NoMouseText)) {
            ImPlot::SetupAxes("s", "deg", ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_NoHighlight);
            ImPlot::SetupLegend(ImPlotLocation_NorthEast, ImPlotLegendFlags_Outside);
            if (!A.t.empty()) {
                ImPlotSpec w;  w.LineColor = k.amber;  w.LineWeight = 1.6f;
                ImPlotSpec g;  g.LineColor = ImVec4(0.75f, 0.80f, 0.82f, 1);  g.LineWeight = 2.2f;
                ImPlotSpec c;  c.LineColor = k.cyan;  c.LineWeight = 2.2f;
                if (s.graph == 0) ImPlot::PlotLine("asked", A.t.data(), A.want.data(), (int)A.t.size(), w);
                ImPlot::PlotLine("built-in", A.t.data(), A.real.data(), (int)A.t.size(), g);
                if (!B.t.empty()) ImPlot::PlotLine("your code", B.t.data(), B.real.data(), (int)B.t.size(), c);
            }
            ImPlot::EndPlot();
        }
        ImGui::End();
    }
    return ran;
}

}  // namespace gui
