// ui_kit.h: the parts every professional interface has and a demo does not.
//   * toasts      short messages that slide in at the top right and fade out (restarted, refused, connected ...)
//   * status      what the header strip shows with small lights: run or pause, simulation or real board, armed or safe
//   * settings    accent colour, panel opacity, animations, shadows. Changed on the HELP page, saved between runs
//   * units       the proper symbols (uT -> µT, M/S2 -> m/s², DEG -> °) for the numbers the menu lines show
#pragma once
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "gui.h"
#include "neon.h"
#include "plots.h"

namespace gui {

// A section title inside a panel, in the display font.
inline void heading(const char* text) {
    ImGui::PushFont(fonts().title, ImGui::GetStyle().FontSizeBase * 0.95f);
    ImGui::TextColored(col().cyan, "%s", text);
    ImGui::PopFont();
}

// ---------------------------------------------------------------- status (filled by the viewer each frame, read by the header strip)
struct Status {
    bool paused = false;
    float speed = 1.0f;
    bool board = false;          // true: a real board is flying (HITL), false: the PC flies
    bool armed = false;
    const char* mode = "";
};
inline Status& status() { static Status s;  return s; }

// ---------------------------------------------------------------- settings: apply and save
inline void restyle() {                           // after any change of accent or opacity
    apply_accent();
    const ImVec4& c = col().cyan;
    neon::tint() = {c.x * 0.45f + 0.05f, c.y * 0.85f, c.z * 0.95f};
    theme(fonts().scale);
    plots_theme();
}
inline std::string settings_path() {
    const char* x = std::getenv("XDG_CONFIG_HOME");
    const char* h = std::getenv("HOME");
    std::string base = x && *x ? std::string(x) : (h && *h ? std::string(h) + "/.config" : std::string());
    return base.empty() ? std::string() : base + "/drone_cube/ui.cfg";
}
inline void settings_save() {
    const std::string p = settings_path();
    if (p.empty()) return;
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(p).parent_path(), ec);
    std::ofstream f(p);
    if (!f) return;
    const Settings& s = settings();
    f << "# the look of the DRONE//CUBE viewer (written by the viewer: HELP page, INTERFACE panel)\n"
      << "accent = " << s.accent << "\npanel_opacity = " << s.panel_opacity << "\nmotion = " << (s.motion ? 1 : 0) << "\nshadows = " << (s.shadows ? 1 : 0) << "\nsound = " << (s.sound ? 1 : 0) << "\n";
}
inline void settings_load() {                     // a missing or damaged file just leaves the defaults
    const std::string p = settings_path();
    std::ifstream f(p);
    std::string line;
    Settings& s = settings();
    while (f && std::getline(f, line)) {
        const size_t eq = line.find('=');
        if (line.empty() || line[0] == '#' || eq == std::string::npos) continue;
        std::string k = line.substr(0, eq), v = line.substr(eq + 1);
        k.erase(k.find_last_not_of(" \t") + 1);  v.erase(0, v.find_first_not_of(" \t"));
        char* end = nullptr;
        const double d = std::strtod(v.c_str(), &end);
        if (end == v.c_str()) continue;
        if (k == "accent") s.accent = (int)d;
        else if (k == "panel_opacity") s.panel_opacity = (float)std::min(1.0, std::max(0.55, d));
        else if (k == "motion") s.motion = d > 0.5;
        else if (k == "shadows") s.shadows = d > 0.5;
        else if (k == "sound") s.sound = d > 0.5;
    }
}

// ---------------------------------------------------------------- toasts
enum class Level { Info, Ok, Warn, Error };
struct Toast { std::string text;  Level level;  double born;  double life; };
inline std::vector<Toast>& toasts() { static std::vector<Toast> t;  return t; }
inline std::string& last_toast_text() { static std::string s;  return s; }      // the newest message ever raised, even after it faded (tests read it)
inline void toast(const std::string& text, Level level = Level::Info) {
    last_toast_text() = text;
    std::vector<Toast>& t = toasts();
    if (!t.empty() && t.back().text == text && ImGui::GetTime() - t.back().born < 1.0) return;      // the same message twice in a row: once is enough
    t.push_back({text, level, ImGui::GetTime(), level == Level::Error ? 6.0 : level == Level::Warn ? 4.5 : 3.2});
    if (t.size() > 5) t.erase(t.begin());
}
inline void toasts_draw(float W) {
    std::vector<Toast>& t = toasts();
    const double now = ImGui::GetTime();
    t.erase(std::remove_if(t.begin(), t.end(), [&](const Toast& x) { return now - x.born > x.life; }), t.end());
    if (t.empty()) return;
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    const Colours& k = col();
    const float s = fonts().scale, w = 340 * s, h = 46 * s, gap = 8 * s;
    float y = 46 * s + 14 * s;
    for (int i = (int)t.size() - 1; i >= 0; --i) {                                   // newest on top
        const Toast& x = t[i];
        const float age = (float)(now - x.born), left = (float)(x.life - (now - x.born));
        const float in = settings().motion ? std::min(1.0f, age / 0.28f) : 1.0f, out = std::min(1.0f, left / 0.4f);
        const float ease = 1 - (1 - in) * (1 - in) * (1 - in);
        const float a = ease * out;
        const float xr = W - 20 * s + (1 - ease) * 60 * s;
        const ImVec2 p0(xr - w, y), p1(xr, y + h);
        ImVec4 c = x.level == Level::Ok ? k.green : x.level == Level::Warn ? k.amber : x.level == Level::Error ? k.red : k.cyan;
        auto U = [&](ImVec4 v, float al) { v.w = al * a;  return ImGui::ColorConvertFloat4ToU32(v); };
        for (int g = 4; g >= 1; --g) dl->AddRectFilled(ImVec2(p0.x - g * 3 * s, p0.y - g * 3 * s + 4 * s), ImVec2(p1.x + g * 3 * s, p1.y + g * 3 * s + 4 * s), U(ImVec4(0, 0, 0, 1), 0.07f), g * 3 * s);
        dl->AddRectFilled(p0, p1, U(ImVec4(0.012f, 0.028f, 0.042f, 1), 0.96f));
        dl->AddRect(p0, p1, U(c, 0.45f));
        dl->AddRectFilled(p0, ImVec2(p0.x + 4 * s, p1.y), U(c, 1));
        const char* tag = x.level == Level::Ok ? "DONE" : x.level == Level::Warn ? "CAUTION" : x.level == Level::Error ? "FAULT" : "INFO";
        dl->AddText(fonts().mono, 11 * s, ImVec2(p0.x + 14 * s, p0.y + 6 * s), U(c, 1), tag);
        dl->AddText(fonts().body ? fonts().body : ImGui::GetFont(), 17 * s, ImVec2(p0.x + 14 * s, p0.y + 19 * s), U(k.text, 1), x.text.c_str());
        // the time left, as a thin bar along the bottom edge
        dl->AddRectFilled(ImVec2(p0.x, p1.y - 2 * s), ImVec2(p0.x + w * std::max(0.0f, left / (float)x.life), p1.y), U(c, 0.8f));
        y += (h + gap) * ease;
    }
}

// ---------------------------------------------------------------- units
// The menu lines carry their unit in capitals ("UT", "M/S2") because the old pixel font had only capitals. Show the proper symbols.
inline const char* pretty_unit(const char* u) {
    struct M { const char* from;  const char* to; };
    static const M m[] = {{"PA", "Pa"}, {"PA/RT S", "Pa/\xE2\x88\x9As"}, {"S", "s"}, {"UT", "\xC2\xB5T"}, {"DEG", "\xC2\xB0"}, {"RAD/S", "rad/s"},
                          {"M/S2", "m/s\xC2\xB2"}, {"M", "m"}, {"KG", "kg"}, {"RPM", "rpm"}, {"N", "N"}, {"M2", "m\xC2\xB2"},
                          {"N/M/S", "N per m/s"}, {"NMS/RAD", "N\xC2\xB7m\xC2\xB7s/rad"}};
    for (const M& e : m) if (std::strcmp(u, e.from) == 0) return e.to;
    return u;
}
// "T+ 02:05.3" from seconds
inline std::string clock_text(double t) {
    if (t < 0) t = 0;
    const int m = (int)(t / 60);
    char b[32];
    std::snprintf(b, sizeof b, "T+ %02d:%04.1f", m % 100, t - 60.0 * m);
    return b;
}

// ---------------------------------------------------------------- the INTERFACE panel (HELP page)
inline void settings_panel(float W) {
    if (!panel_begin("INTERFACE", ImVec2(W - 24, top_margin()), ImVec2(1, 0), 400)) { ImGui::End();  return; }
    Settings& st = settings();
    bool changed = false;
    heading("ACCENT COLOUR");
    ImGui::Separator();
    int n = 0;  const Accent* a = accents(n);
    const float s = fonts().scale, sw = 44 * s;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    for (int i = 0; i < n; ++i) {
        if (i) ImGui::SameLine();
        ImGui::PushID(i);
        const ImVec2 p = ImGui::GetCursorScreenPos();
        if (ImGui::InvisibleButton("sw", ImVec2(sw, 30 * s))) { st.accent = i;  changed = true; }
        const bool hot = ImGui::IsItemHovered();
        const ImU32 c = ImGui::ColorConvertFloat4ToU32(ImVec4(a[i].r, a[i].g, a[i].b, 1));
        dl->AddRectFilled(ImVec2(p.x + 2, p.y + 2), ImVec2(p.x + sw - 4 * s, p.y + 30 * s - 2), c);
        if (st.accent == i) dl->AddRect(ImVec2(p.x - 1, p.y - 1), ImVec2(p.x + sw - 2 * s, p.y + 30 * s), IM_COL32(255, 255, 255, 230), 0, 0, 2.0f);
        else if (hot) dl->AddRect(ImVec2(p.x, p.y), ImVec2(p.x + sw - 3 * s, p.y + 30 * s - 1), IM_COL32(255, 255, 255, 110));
        if (hot) ImGui::SetTooltip("%s", a[i].name);
        ImGui::PopID();
    }
    ImGui::Text("%s", a[std::max(0, std::min(n - 1, st.accent))].name);
    ImGui::Spacing();
    heading("PANELS");
    ImGui::Separator();
    ImGui::SetNextItemWidth(-FLT_MIN);
    changed = ImGui::SliderFloat("##op", &st.panel_opacity, 0.55f, 1.0f, "glass opacity  %.2f") || changed;
    changed = ImGui::Checkbox("Soft shadows under panels", &st.shadows) || changed;
    changed = ImGui::Checkbox("Animations (page slide, scan line, lights)", &st.motion) || changed;
    changed = ImGui::Checkbox("Alarm sound on a failsafe", &st.sound) || changed;
    ImGui::Spacing();
    if (ImGui::Button("Restore defaults")) { st = Settings{};  changed = true;  toast("Interface restored to defaults", Level::Ok); }
    ImGui::SameLine();
    ImGui::TextDisabled("saved automatically");
    static bool dirty = false;
    if (changed) { restyle();  dirty = true; }
    if (dirty && !ImGui::IsMouseDown(0)) { settings_save();  dirty = false; }                      // written once, when the mouse lets go
    ImGui::End();
}

}  // namespace gui
