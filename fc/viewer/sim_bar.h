// sim_bar.h: the little bar at the bottom right: pause, step, speed, reset.
#pragma once
#include <cmath>
#include "neon.h"
#include "sim_clock.h"

namespace gui {
struct SimBar {
    SimClock clock;
    bool draw() {                            // true = Reset was pressed
        bool reset = false;
        const ImVec2 ds = ImGui::GetIO().DisplaySize;
        ImGui::SetNextWindowPos(ImVec2(ds.x - 10, ds.y - 10), ImGuiCond_Always, ImVec2(1, 1));
        if (ImGui::Begin("##simbar", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings)) {
            if (ImGui::Button(clock.paused ? "Play" : "Pause", ImVec2(64, 0))) clock.paused = !clock.paused;
            ImGui::SameLine();  if (ImGui::Button("Step")) clock.step();
            ImGui::SameLine();  ImGui::SetNextItemWidth(110);  ImGui::SliderFloat("##sp", &clock.speed, 0.1f, 4.0f, "x%.1f", ImGuiSliderFlags_Logarithmic);
            ImGui::SameLine();  if (ImGui::Button("1x")) clock.speed = 1;
            ImGui::SameLine();  if (ImGui::Button("Reset")) reset = true;
        }
        ImGui::End();
        return reset;
    }
};
}  // namespace gui
