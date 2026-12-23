// gcs_shell.h: the look of the ground station (piece M1): the side rail with its pages, the strip across the top, the dark background,
// and a helper that puts a panel in a part of the screen. The colours, fonts and panels come from the viewer's gui.h, so both programs look alike.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include "gui.h"

namespace gcsui {

constexpr int N_PAGES = 6;                      // 0 DATA, 1 PLAN, 2 SETUP, 3 CONFIG, 4 LINK, 5 LOGS
inline const char* page_name(int p) { static const char* n[N_PAGES] = {"DATA", "PLAN", "SETUP", "CONFIG", "LINK", "LOGS"};  return n[p]; }
inline const char* page_blurb(int p) {
    static const char* b[N_PAGES] = {"instruments, commands, messages, graphs", "the map and the waypoint list", "checklist, failsafes, sit-still test", "the parameters of the drone", "how this program talks to the drone", "record and look at flights"};
    return b[p];
}
inline bool& rail_open() { static bool v = true;  return v; }

struct Shell { int cur = 0; };

struct StripInfo {                              // what the strip across the top says about the drone
    bool seen = false, ok = false, armed = false, prearm = false, gps = false;
    std::string mode, battery, wait_text;
    int sysid = 0;  float fps = 0;
};

inline void icon(ImDrawList* dl, int page, ImVec2 c, float r, ImU32 k) {         // a small picture for each page, drawn with lines
    const float t = 1.6f * gui::fonts().scale;
    switch (page) {
    case 0:                                                                      // DATA: a gauge
        dl->AddCircle(c, r * 1.1f, k, 24, t);
        dl->AddLine(c, ImVec2(c.x + r * 0.7f, c.y - r * 0.6f), k, t);
        dl->AddLine(ImVec2(c.x - r * 0.8f, c.y + r * 0.5f), ImVec2(c.x + r * 0.8f, c.y + r * 0.5f), k, t);
        break;
    case 1: {                                                                    // PLAN: a path with three points
        const ImVec2 p[3] = {ImVec2(c.x - r, c.y + r * 0.7f), ImVec2(c.x - r * 0.1f, c.y - r * 0.6f), ImVec2(c.x + r, c.y + r * 0.2f)};
        dl->AddPolyline(p, 3, k, 0, t);
        for (const ImVec2& q : p) dl->AddCircleFilled(q, r * 0.25f, k, 10);
        break; }
    case 2:                                                                      // SETUP: a spanner head (a ring with a gap)
        dl->AddCircle(c, r * 0.8f, k, 16, t);
        dl->AddLine(ImVec2(c.x + r * 0.5f, c.y - r * 0.5f), ImVec2(c.x + r * 1.2f, c.y - r * 1.2f), k, t * 1.6f);
        break;
    case 3: {                                                                    // CONFIG: three sliders
        const float knob[3] = {0.45f, -0.35f, 0.15f};
        for (int i = 0; i < 3; ++i) {
            const float x = c.x + (i - 1) * r * 0.95f;
            dl->AddLine(ImVec2(x, c.y - r), ImVec2(x, c.y + r), k, t);
            dl->AddRectFilled(ImVec2(x - r * 0.3f, c.y + knob[i] * r - r * 0.18f), ImVec2(x + r * 0.3f, c.y + knob[i] * r + r * 0.18f), k);
        }
        break; }
    case 4:                                                                      // LINK: two boxes joined
        dl->AddRect(ImVec2(c.x - r * 1.2f, c.y - r * 0.6f), ImVec2(c.x - r * 0.3f, c.y + r * 0.6f), k, 0, 0, t);
        dl->AddRect(ImVec2(c.x + r * 0.3f, c.y - r * 0.6f), ImVec2(c.x + r * 1.2f, c.y + r * 0.6f), k, 0, 0, t);
        dl->AddLine(ImVec2(c.x - r * 0.3f, c.y), ImVec2(c.x + r * 0.3f, c.y), k, t);
        break;
    default:                                                                     // LOGS: a page with lines of text
        dl->AddRect(ImVec2(c.x - r * 0.8f, c.y - r), ImVec2(c.x + r * 0.8f, c.y + r), k, 0, 0, t);
        for (int i = 0; i < 3; ++i) dl->AddLine(ImVec2(c.x - r * 0.45f, c.y - r * 0.5f + i * r * 0.5f), ImVec2(c.x + r * 0.45f, c.y - r * 0.5f + i * r * 0.5f), k, t);
        break;
    }
}

inline void background() {                      // a dark blue wash with a faint grid, behind everything
    ImDrawList* dl = ImGui::GetBackgroundDrawList();
    const ImVec2 D = ImGui::GetIO().DisplaySize;
    dl->AddRectFilledMultiColor(ImVec2(0, 0), D, IM_COL32(4, 12, 18, 255), IM_COL32(4, 12, 18, 255), IM_COL32(2, 6, 10, 255), IM_COL32(2, 6, 10, 255));
    const float g = 48 * gui::fonts().scale;
    for (float x = std::fmod(gui::rail_w(), g); x < D.x; x += g) dl->AddLine(ImVec2(x, 0), ImVec2(x, D.y), IM_COL32(40, 200, 220, 10));
    for (float y = 0; y < D.y; y += g) dl->AddLine(ImVec2(0, y), ImVec2(D.x, y), IM_COL32(40, 200, 220, 10));
}

// The rail on the left and the strip across the top. Returns the page that was clicked (or -1). Call it every frame, first.
inline int rail_and_strip(Shell& sh, const StripInfo& in, float dt) {
    const float s = gui::fonts().scale;
    const ImVec2 DS = ImGui::GetIO().DisplaySize;
    const float full = 190 * s, slim = 62 * s, target = rail_open() ? full : slim;
    float& rw = gui::rail_w();
    if (rw <= 0) rw = target;
    rw += (target - rw) * (1 - std::exp(-dt * 14.0f));
    const float open_f = std::min(1.0f, std::max(0.0f, (rw - slim) / (full - slim)));
    const gui::Colours& k = gui::col();
    auto U = [&](ImVec4 v, float a) { v.w = a;  return ImGui::ColorConvertFloat4ToU32(v); };
    const ImGuiWindowFlags fl = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollWithMouse;
    int clicked = -1;
    ImGui::SetNextWindowPos(ImVec2(0, 0));  ImGui::SetNextWindowSize(ImVec2(rw, DS.y));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));  ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0);
    ImGui::Begin("##rail", nullptr, fl);
    ImGui::PopStyleVar(2);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(ImVec2(0, 0), ImVec2(rw, DS.y), U(ImVec4(0.01f, 0.03f, 0.05f, 1), 0.85f));
    dl->AddLine(ImVec2(rw, 0), ImVec2(rw, DS.y), U(k.cyan, 0.32f), 1);
    dl->AddText(gui::fonts().title, 17 * s, ImVec2(open_f > 0.5f ? 20 * s : 12 * s, 16 * s), U(k.cyan, 1), open_f > 0.5f ? "DRONE//CUBE" : "D//C");
    if (open_f > 0.05f) dl->AddText(gui::fonts().mono, 13 * s, ImVec2(20 * s, 16 * s + 19 * s), U(k.cyan_dim, open_f), "GROUND STATION");
    const float y0 = 84 * s, ih = 50 * s;
    for (int p = 0; p < N_PAGES; ++p) {
        const bool on = p == sh.cur;
        ImGui::SetCursorScreenPos(ImVec2(0, y0 + p * ih));
        ImGui::PushID(p);
        if (ImGui::InvisibleButton("item", ImVec2(rw, ih))) clicked = p;
        const bool hot = ImGui::IsItemHovered();
        ImGui::PopID();
        if (on) { dl->AddRectFilled(ImVec2(0, y0 + p * ih + 6 * s), ImVec2(rw, y0 + (p + 1) * ih - 6 * s), U(k.cyan, 0.10f));  dl->AddRectFilled(ImVec2(0, y0 + p * ih + 6 * s), ImVec2(3 * s, y0 + (p + 1) * ih - 6 * s), U(k.cyan, 1)); }
        else if (hot) dl->AddRectFilled(ImVec2(0, y0 + p * ih + 6 * s), ImVec2(rw, y0 + (p + 1) * ih - 6 * s), U(k.cyan, 0.06f));
        const float cy = y0 + (p + 0.5f) * ih;
        const ImU32 ic = on ? U(k.cyan, 1) : hot ? U(k.text, 0.95f) : U(k.cyan_dim, 1);
        icon(dl, p, ImVec2(31 * s, cy), 9 * s, ic);
        if (open_f > 0.05f) {
            const ImVec2 sz = gui::fonts().title->CalcTextSizeA(15 * s, 1e9f, 0, page_name(p));
            dl->AddText(gui::fonts().title, 15 * s, ImVec2(62 * s, cy - sz.y * 0.5f), on ? U(k.cyan, open_f) : hot ? U(k.text, open_f) : U(k.cyan_dim, open_f), page_name(p));
        }
        if (hot && open_f < 0.5f) ImGui::SetTooltip("%s", page_name(p));
    }
    const float fy = DS.y - 46 * s;                                              // the fold button
    ImGui::SetCursorScreenPos(ImVec2(0, fy));
    if (ImGui::InvisibleButton("fold", ImVec2(rw, 46 * s))) rail_open() = !rail_open();
    const float d = rail_open() ? -1.0f : 1.0f, cx = 31 * s, cy = fy + 23 * s;
    dl->AddTriangleFilled(ImVec2(cx + d * 6 * s, cy), ImVec2(cx - d * 4 * s, cy - 7 * s), ImVec2(cx - d * 4 * s, cy + 7 * s), U(k.cyan_dim, 1));
    if (open_f > 0.05f) dl->AddText(gui::fonts().mono, 12 * s, ImVec2(62 * s, cy - 7 * s), U(k.cyan_dim, open_f), "FOLD  (F4)");
    ImGui::End();

    const float SH = 46 * s;                                                     // the strip: page name on the left, the state of the link and the drone after it
    ImGui::SetNextWindowPos(ImVec2(rw, 0));  ImGui::SetNextWindowSize(ImVec2(std::max(1.0f, DS.x - rw), SH));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));  ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0);
    ImGui::Begin("##strip", nullptr, fl | ImGuiWindowFlags_NoInputs);
    ImGui::PopStyleVar(2);
    dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(ImVec2(rw, 0), ImVec2(DS.x, SH), U(ImVec4(0.01f, 0.03f, 0.05f, 1), 0.80f));
    dl->AddLine(ImVec2(rw, SH), ImVec2(DS.x, SH), U(k.cyan, 0.30f), 1);
    const float x = rw + 22 * s;
    dl->AddText(gui::fonts().title, 20 * s, ImVec2(x, 6 * s), U(k.cyan, 1), page_name(sh.cur));
    dl->AddText(gui::fonts().mono, 13 * s, ImVec2(x, 6 * s + 21 * s), U(k.cyan_dim, 1), page_blurb(sh.cur));
    const float mx = rw + 330 * s;
    const ImVec4 lc = in.ok ? k.green : k.red;
    dl->AddCircleFilled(ImVec2(mx, 17 * s), 6 * s, U(lc, 1));
    dl->AddText(gui::fonts().title, 15 * s, ImVec2(mx + 14 * s, 8 * s), U(lc, 1), in.ok ? "LINK OK" : in.seen ? "LINK LOST" : in.wait_text.c_str());
    if (in.ok) {
        char b[200];
        std::snprintf(b, sizeof b, "%s    %s    %s    %s", in.armed ? "ARMED" : in.prearm ? "ready to arm" : "not ready", in.mode.c_str(), in.gps ? "GPS ok" : "no GPS", in.battery.c_str());
        dl->AddText(gui::fonts().mono, 14 * s, ImVec2(mx + 14 * s, 8 * s + 21 * s), in.armed ? U(k.amber, 1) : U(k.text, 0.9f), b);
    }
    char r[64];  std::snprintf(r, sizeof r, "%.0f FPS%s", in.fps, in.ok ? ("    vehicle " + std::to_string(in.sysid)).c_str() : "");
    const ImVec2 rs = gui::fonts().mono->CalcTextSizeA(14 * s, 1e9f, 0, r);
    dl->AddText(gui::fonts().mono, 14 * s, ImVec2(DS.x - 22 * s - rs.x, 6 * s), U(k.cyan_dim, 1), r);
    ImGui::End();
    return clicked;
}

// Begin a panel that covers a part of the screen below the strip and right of the rail: x0..x1 and y0..y1 are fractions (0 to 1) of that area.
inline bool place(const char* name, float x0, float y0, float x1, float y1, ImGuiWindowFlags extra = 0) {
    const float s = gui::fonts().scale, gap = 8 * s;
    const ImVec2 D = ImGui::GetIO().DisplaySize;
    const float L = gui::rail_w() + 6 * s, T = gui::top_margin(), R = D.x - 6 * s, B = D.y - 6 * s;
    const float W = R - L, H = B - T;
    ImGui::SetNextWindowPos(ImVec2(L + x0 * W + gap * 0.5f, T + y0 * H + gap * 0.5f));
    ImGui::SetNextWindowSize(ImVec2((x1 - x0) * W - gap, (y1 - y0) * H - gap));
    return ImGui::Begin(name, nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | extra);
}

}  // namespace gcsui
