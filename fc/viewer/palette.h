// palette.h: Ctrl+K opens a box on top of everything. Type a few letters, press Enter: go to a page, restart, arm, change the accent...
// Up and Down choose, Enter runs, Esc closes. The commands are made by the viewer (it knows what can be done) and handed in.
#pragma once
#include <algorithm>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>
#include "fuzzy.h"
#include "gui.h"
#include "ui_kit.h"

namespace gui {

struct Command {
    std::string name;                // "Go to PID"
    std::string hint;                // "F5", "Ctrl+Z" ... or ""
    std::function<void()> run;
    std::function<bool()> enabled;   // empty = always
};

struct Palette {
    bool open = false;
    char query[64] = "";
    int sel = 0;
    bool focus = false;
    std::vector<std::string> recent;                // names, newest first
};

// Returns true while the palette is open (the caller may ignore other keys then; typing is already blocked by WantTextInput).
inline bool palette_draw(Palette& p, const std::vector<Command>& cmds, float W, float H) {
    ImGuiIO& io = ImGui::GetIO();
    if (ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_K)) { p.open = !p.open;  p.query[0] = 0;  p.sel = 0;  p.focus = true; }
    if (!p.open) return false;
    if (ImGui::IsKeyPressed(ImGuiKey_Escape)) { p.open = false;  return false; }

    // matches: scored, best first; with an empty query the recently used ones come first
    struct Hit { int idx;  int score; };
    std::vector<Hit> hits;
    for (int i = 0; i < (int)cmds.size(); ++i) {
        int sc = p.query[0] ? fuzzy::score(p.query, cmds[i].name) : 0;
        if (sc < 0) continue;
        if (!p.query[0]) { auto it = std::find(p.recent.begin(), p.recent.end(), cmds[i].name);  if (it != p.recent.end()) sc = 1000 - (int)(it - p.recent.begin()); }
        hits.push_back({i, sc});
    }
    std::stable_sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) { return a.score > b.score; });
    const int n = (int)hits.size();
    if (ImGui::IsKeyPressed(ImGuiKey_DownArrow)) p.sel = n ? (p.sel + 1) % n : 0;
    if (ImGui::IsKeyPressed(ImGuiKey_UpArrow)) p.sel = n ? (p.sel + n - 1) % n : 0;
    p.sel = std::max(0, std::min(p.sel, std::max(0, n - 1)));

    const float sc = fonts().scale, w = 520 * sc;
    // dim everything behind: a see-through full-screen window, put in front of the pages but under the palette
    // Windows are put in front only on the frame the palette opens. Doing it every frame would take the focus away from the
    // text box each time, and nothing could be typed. The dim window takes the clicks, so the pages behind cannot be pressed.
    const bool opening = p.focus;
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(W, H));
    if (opening) ImGui::SetNextWindowFocus();
    ImGui::PushStyleColor(ImGuiCol_WindowBg, IM_COL32(0, 4, 8, 150));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0);
    bool clicked_outside = false;
    ImGui::Begin("##dim", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoFocusOnAppearing);
    clicked_outside = ImGui::IsWindowHovered() && ImGui::IsMouseClicked(ImGuiMouseButton_Left);
    ImGui::End();
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
    ImGui::SetNextWindowPos(ImVec2(W / 2, H * 0.2f), ImGuiCond_Always, ImVec2(0.5f, 0));
    ImGui::SetNextWindowSize(ImVec2(w, 0));
    if (opening) ImGui::SetNextWindowFocus();
    ImGuiWindowFlags f = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings;
    bool run = false;
    if (ImGui::Begin("##palette", nullptr, f)) {
        heading("COMMAND");
        if (p.focus) { ImGui::SetKeyboardFocusHere();  p.focus = false; }
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::InputTextWithHint("##q", "type to search: page, action, setting...", p.query, sizeof p.query, ImGuiInputTextFlags_EnterReturnsTrue)) run = true;
        if (ImGui::IsItemEdited()) p.sel = 0;
        ImGui::Separator();
        const int shown = std::min(n, 9);
        for (int i = 0; i < shown; ++i) {
            const Command& c = cmds[hits[i].idx];
            const bool on = !c.enabled || c.enabled();
            ImGui::PushID(i);
            ImGui::BeginDisabled(!on);
            if (ImGui::Selectable(c.name.c_str(), i == p.sel, 0, ImVec2(w - 24 * sc - 90 * sc, 0))) { p.sel = i;  run = true; }
            ImGui::EndDisabled();
            if (!c.hint.empty()) { ImGui::SameLine(w - 90 * sc);  ImGui::TextDisabled("%s", c.hint.c_str()); }
            ImGui::PopID();
        }
        if (!n) ImGui::TextDisabled("nothing matches \"%s\"", p.query);
        else if (n > shown) ImGui::TextDisabled("+ %d more: keep typing", n - shown);
        ImGui::End();
    }
    if (clicked_outside && !run) { p.open = false;  return false; }
    if (run && n) {
        const Command& c = cmds[hits[p.sel].idx];
        if (!c.enabled || c.enabled()) {
            p.recent.erase(std::remove(p.recent.begin(), p.recent.end(), c.name), p.recent.end());
            p.recent.insert(p.recent.begin(), c.name);
            if (p.recent.size() > 6) p.recent.pop_back();
            p.open = false;
            c.run();
        } else toast(c.name + " is not available now", Level::Warn);
    }
    (void)io;
    return p.open;
}

}  // namespace gui
