// pages.h: the pages of the viewer and the way you move between them.
//   FLIGHT   the pilot's panel and the head-up display        VEHICLE  the drone's numbers, its look, the weather
//   SENSORS  the live graphs and the sensor knobs             HELP     every key
// A navigation bar across the top shows the pages. Click one, press F5..F8, Tab / Shift+Tab, or "," and "." to move.
// The old page slides out and fades while the new one slides in from the side it lies on, with a bright scan line sweeping across.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "gui.h"
#include "menu.h"

namespace gui {

constexpr int N_PAGES = 8;                  // 0 FLIGHT, 1 VEHICLE, 2 SENSORS, 3 HELP, 4 WORLD, 5 PID, 6 KALMAN, 7 HITL
constexpr int RAIL_ORDER[N_PAGES] = {0, 1, 4, 2, 5, 6, 7, 3};      // the order on the side rail; the page numbers stay as they were
inline int rail_pos(int page) {
    for (int i = 0; i < N_PAGES; ++i) {
        if (RAIL_ORDER[i] == page) return i;
    }
    return 0;
}
inline const char* page_name(int i) {
    static const char* n[N_PAGES] = {"FLIGHT", "VEHICLE", "SENSORS", "HELP", "WORLD", "PID", "KALMAN", "HITL"};
    return n[i];
}

struct Pager {
    int cur = 0, prev = -1, dir = 1;
    float t = 1;                                         // 0 = the move just began, 1 = finished
    float underline_x = -1, underline_w = 0;             // the glowing bar under the active tab chases its tab
    static constexpr float SECONDS = 0.42f;

    void go(int p) {
        p = ((p % N_PAGES) + N_PAGES) % N_PAGES;
        if (p == cur) return;
        prev = cur;  cur = p;  dir = rail_pos(cur) > rail_pos(prev) ? 1 : -1;  t = 0;
    }
    void step(int d) { go(RAIL_ORDER[((rail_pos(cur) + d) % N_PAGES + N_PAGES) % N_PAGES]); }
    void update(float dt) {
        if (t < 1) t = std::min(1.0f, t + dt / SECONDS);
        if (t >= 1) prev = -1;
    }
    bool moving() const { return prev >= 0; }
    float ease() const { const float u = 1 - t;  return 1 - u * u * u * u; }           // fast start, soft landing
    float distance() const { return 260.0f * fonts().scale; }

    // Draw the pages. `fn(page, live)` draws one page; live is false for the page that is leaving (look, but do not touch).
    template <class F> void draw(F&& fn) {
        const float e = ease();
        if (moving()) {                                  // the leaving page
            slide_dx() = -dir * e * distance();
            ImGui::PushStyleVar(ImGuiStyleVar_Alpha, std::max(0.0f, 1 - e * 1.6f));
            ImGui::BeginDisabled(true);
            fn(prev, false);
            ImGui::EndDisabled();
            ImGui::PopStyleVar();
        }
        slide_dx() = moving() ? dir * (1 - e) * distance() : 0.0f;
        ImGui::PushStyleVar(ImGuiStyleVar_Alpha, moving() ? std::min(1.0f, e * 1.3f) : 1.0f);
        fn(cur, true);
        ImGui::PopStyleVar();
        slide_dx() = 0;
    }
    float alpha() const { return moving() ? std::min(1.0f, ease() * 1.3f) : 1.0f; }     // for what is drawn without panels (the head-up display)
};

// A vertical scan line that crosses the screen during a page change, with a soft glow trailing behind it.
inline void scan_sweep(const Pager& p, float W, float H) {
    if (!p.moving()) return;
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    const float e = p.ease(), s = fonts().scale;
    const float x = p.dir > 0 ? W * e : W * (1 - e);
    const float a = std::sin(3.14159265f * p.t);          // fades in, then out
    ImVec4 c = col().cyan;
    auto U = [&](float al) { c.w = al * a;  return ImGui::ColorConvertFloat4ToU32(c); };
    const float tail = 220 * s * (p.dir > 0 ? -1.0f : 1.0f);
    dl->AddRectFilledMultiColor(ImVec2(x, 0), ImVec2(x + tail, H), U(0.28f), U(0), U(0), U(0.28f));
    dl->AddLine(ImVec2(x, 0), ImVec2(x, H), U(0.95f), 2.0f);
}

// The navigation bar. Returns the page the user clicked (or -1).
inline int nav_bar(Pager& pg, float W, float dt, double sim_time, float fps, bool armed) {
    const float s = fonts().scale;
    const float H = 54 * s, tab_w = 150 * s, total = tab_w * N_PAGES, x0 = (W - total) * 0.5f;
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(W, H));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0);
    ImGui::Begin("##nav", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoMove |
                                    ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar(2);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const Colours& k = col();
    auto U = [&](ImVec4 v, float a) { v.w = a;  return ImGui::ColorConvertFloat4ToU32(v); };

    // the strip: dark glass fading out downwards, and a thin line at its foot with the tab area cut out of it as a "notch"
    dl->AddRectFilledMultiColor(ImVec2(0, 0), ImVec2(W, H), U(ImVec4(0.01f, 0.03f, 0.05f, 1), 0.88f), U(ImVec4(0.01f, 0.03f, 0.05f, 1), 0.88f),
                                U(ImVec4(0.01f, 0.03f, 0.05f, 1), 0.35f), U(ImVec4(0.01f, 0.03f, 0.05f, 1), 0.35f));
    dl->AddLine(ImVec2(0, H), ImVec2(x0 - 24 * s, H), U(k.cyan, 0.30f), 1);
    dl->AddLine(ImVec2(x0 - 24 * s, H), ImVec2(x0 - 4 * s, H - 12 * s), U(k.cyan, 0.30f), 1);
    dl->AddLine(ImVec2(x0 - 4 * s, H - 12 * s), ImVec2(x0 + total + 4 * s, H - 12 * s), U(k.cyan, 0.30f), 1);
    dl->AddLine(ImVec2(x0 + total + 4 * s, H - 12 * s), ImVec2(x0 + total + 24 * s, H), U(k.cyan, 0.30f), 1);
    dl->AddLine(ImVec2(x0 + total + 24 * s, H), ImVec2(W, H), U(k.cyan, 0.30f), 1);

    ImFont* title = fonts().title;  ImFont* mono = fonts().mono;
    // left: the name of the program; right: the clock and the frame rate
    {   const float fs = 19 * s;
        dl->AddText(title, fs, ImVec2(22 * s, 12 * s), U(k.cyan, 1), "DRONE//CUBE");
        const float ms = 14 * s;
        dl->AddText(mono, ms, ImVec2(22 * s, 12 * s + fs + 1 * s), U(k.cyan_dim, 1), "FLIGHT VIEWER  SIMULATION");
        char b[64];
        std::snprintf(b, sizeof b, "T+ %06.1f S", sim_time);
        const ImVec2 sz = mono->CalcTextSizeA(16 * s, 1e9f, 0, b);
        dl->AddText(mono, 16 * s, ImVec2(W - 22 * s - sz.x, 10 * s), U(k.text, 0.95f), b);
        std::snprintf(b, sizeof b, "%.0f FPS    %s", fps, armed ? "ARMED" : "SAFE");
        const ImVec2 sz2 = mono->CalcTextSizeA(14 * s, 1e9f, 0, b);
        dl->AddText(mono, 14 * s, ImVec2(W - 22 * s - sz2.x, 12 * s + 18 * s), armed ? U(k.green, 1) : U(k.cyan_dim, 1), b);
    }

    int clicked = -1;
    for (int i = 0; i < N_PAGES; ++i) {
        const ImVec2 a(x0 + i * tab_w, 0), b(x0 + (i + 1) * tab_w, H - 12 * s);
        ImGui::SetCursorScreenPos(a);
        ImGui::PushID(i);
        if (ImGui::InvisibleButton("tab", ImVec2(tab_w, H - 12 * s))) clicked = i;
        const bool hot = ImGui::IsItemHovered();
        ImGui::PopID();
        const bool on = i == pg.cur;
        if (hot && !on) dl->AddRectFilled(a, b, U(k.cyan, 0.08f));
        char num[8];  std::snprintf(num, sizeof num, "%02d", i + 1);
        const char* name = page_name(i);
        const float fs = 17 * s;
        const ImVec2 nsz = title->CalcTextSizeA(fs, 1e9f, 0, name);
        const float cx = (a.x + b.x) * 0.5f, cy = (a.y + b.y) * 0.5f;
        const ImU32 tc = on ? U(k.cyan, 1) : hot ? U(k.text, 0.95f) : U(k.cyan_dim, 1);
        dl->AddText(mono, 12 * s, ImVec2(cx - nsz.x * 0.5f - 22 * s, cy - 14 * s), on ? U(k.amber, 1) : U(k.cyan_dim, 0.8f), num);
        dl->AddText(title, fs, ImVec2(cx - nsz.x * 0.5f, cy - nsz.y * 0.5f + 1 * s), tc, name);
    }

    // the glowing bar under the tabs: it slides to the active tab (exponential chase, the same speed whatever the frame rate)
    {   const float tx = x0 + pg.cur * tab_w + 14 * s, tw = tab_w - 28 * s;
        if (pg.underline_x < 0) { pg.underline_x = tx;  pg.underline_w = tw; }
        const float f = 1 - std::exp(-dt * 16.0f);
        pg.underline_x += (tx - pg.underline_x) * f;  pg.underline_w += (tw - pg.underline_w) * f;
        const float y = H - 12 * s;
        const float u0 = pg.underline_x, u1 = pg.underline_x + pg.underline_w;
        for (int g = 3; g >= 1; --g)                                               // a few widening, fainter lines = the glow
            dl->AddRectFilled(ImVec2(u0 - g * 2 * s, y - g * 2 * s), ImVec2(u1 + g * 2 * s, y + 2 * s + g * 1 * s), U(k.cyan, 0.05f), 3 * s);
        dl->AddRectFilled(ImVec2(u0, y - 2 * s), ImVec2(u1, y + 1 * s), U(k.cyan, 1));
        dl->AddTriangleFilled(ImVec2((u0 + u1) * 0.5f - 5 * s, y - 2 * s), ImVec2((u0 + u1) * 0.5f + 5 * s, y - 2 * s), ImVec2((u0 + u1) * 0.5f, y - 8 * s), U(k.cyan, 0.9f));
    }
    ImGui::End();
    return clicked;
}

// A section title inside a panel, in the display font.
inline void heading(const char* text) {
    ImGui::PushFont(fonts().title, ImGui::GetStyle().FontSizeBase * 0.95f);
    ImGui::TextColored(col().cyan, "%s", text);
    ImGui::PopFont();
}

// The lines of one menu group as touch-friendly rows: name, value, minus and plus, and a button back to the file's number.
// Returns true when a number changed (the viewer restarts the run, or rebuilds the vehicle, exactly as it did for the keyboard menu).
inline bool menu_group_rows(Menu& m, const char* group) {
    int gi = -1;
    for (int g = 0; g < (int)m.groups.size(); ++g) if (m.groups[g] == group) gi = g;
    if (gi < 0) return false;
    bool changed = false;
    const int keep_g = m.group, keep_l = m.line;
    m.group = gi;
    const std::vector<int> mine = m.lines();
    const float s = fonts().scale;
    for (int k = 0; k < (int)mine.size(); ++k) {
        MenuItem& it = m.items[mine[k]];
        m.line = k;
        const bool differs = *it.value != it.file_value;
        char value[48];
        if (it.n_names > 0) std::snprintf(value, sizeof value, "%s", it.names[(int)std::lround(*it.value) % it.n_names]);
        else if (it.is_switch) std::snprintf(value, sizeof value, "%s", *it.value > 0.5 ? "ON" : "OFF");
        else std::snprintf(value, sizeof value, "%.4g %s", *it.value, it.unit);
        ImGui::PushID(mine[k]);
        ImGui::PushStyleColor(ImGuiCol_Text, differs ? col().amber : col().text);
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(it.label);
        ImGui::PopStyleColor();
        const float bw = 26 * s, right = ImGui::GetContentRegionAvail().x;
        ImGui::SameLine(right - 205 * s - bw * 3 - 24 * s);
        ImGui::PushFont(fonts().mono, ImGui::GetStyle().FontSizeBase);
        ImGui::AlignTextToFramePadding();
        ImGui::TextColored(differs ? col().amber : col().cyan, "%s", value);
        ImGui::PopFont();
        ImGui::SameLine(right - bw * 3 - 16 * s);
        if (ImGui::Button("-", ImVec2(bw, 0))) changed = m.change(-1) || changed;
        ImGui::SameLine();
        if (ImGui::Button("+", ImVec2(bw, 0))) changed = m.change(+1) || changed;
        ImGui::SameLine();
        ImGui::BeginDisabled(!differs);
        if (ImGui::Button("<", ImVec2(bw, 0))) changed = m.reset() || changed;
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("back to the number in your file");
        ImGui::PopID();
        if (changed) { m.group = gi;  m.line = k;  break; }     // leave the selection on the line that changed
    }
    if (!changed) { m.group = keep_g;  m.line = keep_l; }
    return changed;
}

// the HELP page: every key, in two columns of a panel
inline void help_panel(float W) {
    if (!panel_begin("CONTROLS", ImVec2(W * 0.5f, top_margin()), ImVec2(0.5f, 0), 720)) { ImGui::End();  return; }
    struct Row { const char* key;  const char* what; };
    static const Row fly[] = {
        {"J  L", "roll left / right"},       {"I  K", "pitch forward / back"},   {"U  O", "turn left / right"},
        {"Z  X", "throttle up / down"},      {"M", "slow motion (hold)"},         {"SPACE", "restart the flight"},
        {"C", "camera: follow / free"},      {"WASD RF  arrows", "free camera (after C)"}, {"ESC", "quit"},
    };
    static const Row look[] = {
        {"F5-F8", "jump to a page"},         {"TAB  SHIFT+TAB", "next / previous page"}, {", .", "previous / next page"},
        {"F2", "HUD: auto / on / off"},  {"F3", "neon / daylight scene"},     {"V", "next drone model"},
        {"P", "next colour theme"},          {"F4", "fold the side rail"},          {"1-9", "barometer keys, see SENSORS"},
    };
    heading("FLY");
    ImGui::Separator();
    for (const Row& r : fly) { ImGui::TextColored(col().amber, "%s", r.key);  ImGui::SameLine(190 * fonts().scale);  ImGui::TextUnformatted(r.what); }
    ImGui::Spacing();
    heading("LOOK  AND  NAVIGATE");
    ImGui::Separator();
    for (const Row& r : look) { ImGui::TextColored(col().amber, "%s", r.key);  ImGui::SameLine(190 * fonts().scale);  ImGui::TextUnformatted(r.what); }
    ImGui::Spacing();
    ImGui::TextDisabled("Every number you change here is in memory only: your config files are never written.");
    ImGui::End();
}

}  // namespace gui
