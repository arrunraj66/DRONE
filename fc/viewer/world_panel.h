// world_panel.h: the World window (piece 48): the town on and off, the flying arena, the style (neon or daylight), time of day, fog and rain.
#pragma once
#include "gui.h"

namespace gui {

struct WorldUi {
    bool on = true;            // buildings, trees, wind columns: the pictures AND the physics (switching it restarts the run)
    bool arena = true;         // geofence, home, mission route
    float time = 14, fog = 0, rain = 0;
};

// Returns true when the "solids" tick changed (the viewer then restarts the run so the simulator gets, or loses, the obstacles).
inline bool world_panel(WorldUi& u, bool& neon, const char* status, bool alert, bool docked = false) {
    const ImGuiIO& io = ImGui::GetIO();
    if (!docked) ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - 16, io.DisplaySize.y - 16), ImGuiCond_FirstUseEver, ImVec2(1, 1));      // you can drag it away
    if (!docked) ImGui::SetNextWindowSize(ImVec2(320, 0), ImGuiCond_FirstUseEver);
    if (!docked) ImGui::SetNextWindowCollapsed(true, ImGuiCond_FirstUseEver);                                                               // starts folded so it does not cover the Vehicle panel
    if (docked) panel_begin("ENVIRONMENT", ImVec2(24, top_margin()), ImVec2(0, 0), 420);
    else ImGui::Begin("World", nullptr, ImGuiWindowFlags_NoResize);
    const bool toggled = ImGui::Checkbox("Town (restarts the run)", &u.on);
    ImGui::Checkbox("Arena: fence, home, mission", &u.arena);
    int style = neon ? 0 : 1;
    ImGui::RadioButton("Neon", &style, 0);  ImGui::SameLine();  ImGui::RadioButton("Realistic", &style, 1);
    neon = style == 0;
    ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::SliderFloat("##t", &u.time, 0.0f, 24.0f, "time of day  %.1f h");
    ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::SliderFloat("##f", &u.fog, 0.0f, 1.0f, "fog  %.2f");
    ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::SliderFloat("##r", &u.rain, 0.0f, 1.0f, "rain  %.2f");
    ImGui::TextColored(alert ? col().red : col().green, "%s", status);
    ImGui::TextDisabled("time and fog show in the daylight style");
    ImGui::End();
    return toggled;
}

}  // namespace gui
