// subtabs.h: small tabs in the middle of the top strip, for a page that has more than one view (SENSORS, VEHICLE, later more).
#pragma once
#include "rail.h"

namespace gui {

// names: the tab names, cur: the selected one (a click changes it). Call it once per frame, from the page that owns the tabs, only when `live`.
inline bool sub_tabs(const char* const* names, int n, int& cur, float W) {
    const float s = fonts().scale, tw = (n > 5 ? 104 : 128) * s, total = tw * n, h = 36 * s, y = 5 * s;
    const float x0 = rail_w() + (W - rail_w() - total) * 0.5f;
    ImGui::SetNextWindowPos(ImVec2(x0, y));
    ImGui::SetNextWindowSize(ImVec2(total, h));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0);
    ImGui::Begin("##subtabs", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoMove |
                                       ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar(2);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const Colours& k = col();
    auto U = [&](ImVec4 v, float a) { v.w = a;  return ImGui::ColorConvertFloat4ToU32(v); };
    bool changed = false;
    for (int i = 0; i < n; ++i) {
        const ImVec2 a(x0 + i * tw, y), b(x0 + (i + 1) * tw, y + h);
        ImGui::SetCursorScreenPos(a);
        ImGui::PushID(i);
        if (ImGui::InvisibleButton("tab", ImVec2(tw, h))) {
            changed = cur != i;
            cur = i;
        }
        const bool hot = ImGui::IsItemHovered();
        ImGui::PopID();
        const bool on = i == cur;
        if (hot && !on) dl->AddRectFilled(a, b, U(k.cyan, 0.07f));
        const ImVec2 sz = fonts().title->CalcTextSizeA(14 * s, 1e9f, 0, names[i]);
        dl->AddText(fonts().title, 14 * s, ImVec2((a.x + b.x - sz.x) * 0.5f, (a.y + b.y - sz.y) * 0.5f), on ? U(k.cyan, 1) : hot ? U(k.text, 0.95f) : U(k.cyan_dim, 1), names[i]);
        if (on) {
            for (int g = 2; g >= 1; --g) dl->AddRectFilled(ImVec2(a.x + 10 * s - g * 2 * s, b.y - 4 * s - g * s), ImVec2(b.x - 10 * s + g * 2 * s, b.y - 1 * s + g * s), U(k.cyan, 0.06f), 2 * s);
            dl->AddRectFilled(ImVec2(a.x + 10 * s, b.y - 4 * s), ImVec2(b.x - 10 * s, b.y - 2 * s), U(k.cyan, 1));
        }
    }
    ImGui::End();
    return changed;
}

}  // namespace gui
