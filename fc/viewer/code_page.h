// code_page.h: the CODE tab of the PID page (piece 64d2, attitude filter added in 64f2). You type the rate loop, the angle loop or the
// attitude filter (Kalman) in C++, press BUILD, and the drone flies with it. The compiler's complaints come back with line numbers. The work is done by usercode::Editor (libs/user_code.h).
#pragma once
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include "flight.h"
#include "gui.h"
#include "pid_page.h"
#include "user_code.h"

namespace gui {

struct CodeUi {
    int block = 0;               // 0 = rate loop, 1 = angle loop, 2 = attitude filter
    int jump_pos = -1;           // move the text cursor here on the next frame (a click on an error)
    bool focus = false;
    int cursor_line = 1;
};

namespace detail {
struct CodeCb { std::string* s;  CodeUi* ui; };
inline int code_cb(ImGuiInputTextCallbackData* d) {
    CodeCb* c = static_cast<CodeCb*>(d->UserData);
    if (d->EventFlag == ImGuiInputTextFlags_CallbackResize) { c->s->resize((size_t)d->BufTextLen);  d->Buf = const_cast<char*>(c->s->c_str());  return 0; }
    if (c->ui->jump_pos >= 0) { const int p = std::min(c->ui->jump_pos, d->BufTextLen);  d->CursorPos = d->SelectionStart = d->SelectionEnd = p;  c->ui->jump_pos = -1; }
    int line = 1;
    for (int i = 0; i < d->CursorPos && i < d->BufTextLen; ++i) line += d->Buf[i] == '\n';
    c->ui->cursor_line = line;
    return 0;
}
inline int line_start(const std::string& t, int line) {          // character position where line number `line` (1 = first) begins
    int pos = 0;
    for (int l = 1; l < line && pos < (int)t.size(); ++pos) if (t[(size_t)pos] == '\n') ++l;
    return pos;
}
}  // namespace detail

// Returns true when the set of typed functions that the flight code uses has changed: the caller then hands the flight code the new hooks.
inline bool code_panel(PidUi& u, CodeUi& ui, usercode::Editor& ed, const Flight& fl) {
    const Colours& k = col();
    const float sc = fonts().scale;
    bool changed = false;
    panel_begin("CODE", ImVec2(24, top_margin()), ImVec2(0, 0), 560);
    usercode::Block& b = ed.blocks[(size_t)ui.block];
    const size_t bi = (size_t)ui.block;
    ImGui::RadioButton("RATE LOOP", &ui.block, 0);  ImGui::SameLine();  ImGui::RadioButton("ANGLE LOOP", &ui.block, 1);  ImGui::SameLine();  ImGui::RadioButton("ATTITUDE FILTER", &ui.block, 2);
    ImGui::SameLine();
    bool on = b.on;
    if (ImGui::Checkbox("fly this one", &on)) { ed.set_on(bi, on);  changed = true; }
    ImGui::TextDisabled("%s", ui.block == 0 ? "Rate loop: wanted turning rate and the gyro in, a push on the motors out."
                              : ui.block == 1 ? "Angle loop: the angle error in, a wanted turning rate out."
                                              : "Attitude filter: gyro, accelerometer, compass and the GPS tilt fix in, which way the drone points (a quaternion) out.");
    const float h = std::max(180.0f * sc, ImGui::GetIO().DisplaySize.y - top_margin() - 500.0f * sc);
    detail::CodeCb cb{&b.text, &ui};
    if (ui.focus) { ImGui::SetKeyboardFocusHere();  ui.focus = false; }
    ImGui::PushFont(fonts().mono, ImGui::GetStyle().FontSizeBase * 0.85f);
    const bool edited = ImGui::InputTextMultiline("##code", const_cast<char*>(b.text.c_str()), b.text.capacity() + 1, ImVec2(-FLT_MIN, h),
        ImGuiInputTextFlags_AllowTabInput | ImGuiInputTextFlags_CallbackResize | ImGuiInputTextFlags_CallbackAlways, detail::code_cb, &cb);
    ImGui::PopFont();
    if (edited) b.text.resize(std::strlen(b.text.c_str()));
    ImGui::TextDisabled("cursor on line %d", ui.cursor_line);
    if (ImGui::Button("BUILD", ImVec2(110 * sc, 0))) changed = ed.build(bi) || changed;
    ImGui::SameLine();
    if (ImGui::Button("SAVE")) ed.save(bi);
    ImGui::SameLine();
    if (ui.block < 2) {
        if (ImGui::Button("STARTER FILE")) ed.reset_to_template(bi);
        ImGui::SameLine();
        ImGui::TextDisabled("(the starter file flies exactly like the built-in loop)");
    } else {
        if (ImGui::Button("STARTER: KALMAN")) ed.reset_to_template(bi);
        ImGui::SameLine();
        if (ImGui::Button("STARTER: COMPLEMENTARY")) {
            std::ifstream f(std::string(REPO_DIR) + "/config/templates/attitude_complementary.cpp");
            const std::string s((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
            if (!s.empty()) b.text = s;
        }
        ImGui::SameLine();
        ImGui::TextDisabled("(only the box changes: press BUILD to fly it)");
    }
    // what the compiler said, and what is flying
    const ImVec4 sc_col = !b.last_ok ? k.red : ed.edited_since_build(bi) ? k.amber : k.green;
    ImGui::PushTextWrapPos(0);
    ImGui::TextColored(sc_col, "%s%s", b.status.c_str(), (b.last_ok && b.lib && ed.edited_since_build(bi)) ? "   (edited since: press BUILD)" : "");
    const plug::Sandbox& sb = plug::Sandbox::instance();
    if (sb.faulted()) ImGui::TextColored(k.red, "TYPED CODE SWITCHED OFF: %s. The built-in loops are flying. BUILD again to try once more.", sb.fault_text().c_str());
    else if (fl.user_fault()) ImGui::TextColored(k.red, "TYPED CODE SWITCHED OFF: %s. The built-in loops are flying. BUILD again to try once more.", fl.user_fault());
    ImGui::TextDisabled("flying now:  rate loop = %s,  angle loop = %s,  attitude = %s", fl.user_rate_active() ? "YOUR CODE" : "built-in", fl.user_angle_active() ? "YOUR CODE" : "built-in",
                        fl.user_att_active() ? "YOUR FILTER" : "built-in estimator");
    if (ui.block == 2 && fl.user_att_active()) {                      // the numbers the filter offers (att_debug), asked under the guard
        double dbg[8] = {0};
        if (plug::Sandbox::instance().debug_numbers(dbg, 8) >= 6)
            ImGui::TextDisabled("your filter says:  unsure of roll %.2f, pitch %.2f, yaw %.2f degrees;  gyro bias guess %.4f %.4f %.4f rad/s", dbg[0], dbg[1], dbg[2], dbg[3], dbg[4], dbg[5]);
    }
    if (ui.block == 2) ImGui::TextDisabled("To see it work: BUILD, then use the TRY IT step below, or fly on the FLIGHT page. Without GPS an accelerometer-only filter cannot beat the gyro.");
    int shown = 0;
    for (const plug::Diag& d : b.diags) {
        if (++shown > 8) { ImGui::TextDisabled("... more in the full compiler output below");  break; }
        ImGui::PushID(shown);
        char lab[24];  std::snprintf(lab, sizeof lab, "line %d", d.line);
        if (ImGui::SmallButton(lab)) { ui.jump_pos = detail::line_start(b.text, d.line);  ui.focus = true; }
        ImGui::PopID();
        ImGui::SameLine();
        ImGui::TextColored(d.error ? k.red : k.amber, "%s: %s", d.error ? "error" : "warning", d.text.c_str());
    }
    if (!b.log.empty() && ImGui::CollapsingHeader("full compiler output")) {
        ImGui::PushFont(fonts().mono, ImGui::GetStyle().FontSizeBase * 0.85f);
        ImGui::BeginChild("##log", ImVec2(0, 130 * sc), true);
        ImGui::TextUnformatted(b.log.c_str());
        ImGui::EndChild();
        ImGui::PopFont();
    }
    ImGui::Separator();
    ImGui::TextColored(k.amber, "TRY IT");
    ImGui::RadioButton("roll", &u.axis, 0);  ImGui::SameLine();  ImGui::RadioButton("pitch", &u.axis, 1);
    ImGui::SameLine();
    if (ImGui::Button(u.running ? "running..." : "Run the step", ImVec2(140 * sc, 0)) && !u.running) u.pending = true;
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::SliderFloat("##sd", &u.step_deg, 2, 30, "step  %.0f degrees");
    ImGui::TextDisabled("The gains on the TUNE tab do not reach your code: its numbers are in your file. SPACE puts the drone back to hover.");
    ImGui::PopTextWrapPos();
    ImGui::End();
    return changed;
}

}  // namespace gui
