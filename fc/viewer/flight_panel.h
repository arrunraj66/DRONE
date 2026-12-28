// flight_panel.h: the pilot's buttons. Arm, take off, hold, land, and what the drone thinks it is doing.
// This is the first piece of the project that belongs to a PILOT rather than to someone building a drone,
// so it is kept apart from the Vehicle panel. When the ground station arrives it moves there whole.
#pragma once
#include <cmath>
#include "flight.h"
#include "gui.h"
#include "safety.h"

namespace gui {

// `truth_m` is the real height, which only a simulator knows: it is shown next to what the drone
// believes so the two can be compared.
inline void flight_panel(Flight& f, double truth_m, float screen_w) {
    if (!panel_begin("FLIGHT CONTROL", ImVec2(24, top_margin()), ImVec2(0, 0), 340)) { ImGui::End();  return; }
    (void)screen_w;

    const ImVec4 green(0.24f, 0.86f, 0.59f, 1), amber(1.00f, 0.71f, 0.33f, 1), grey(0.55f, 0.58f, 0.63f, 1);
    const char* what = "on the stick";
    ImVec4 colour = grey;
    switch (f.mode()) {
        case Flight::Mode::TakingOff: what = "taking off";     colour = amber;  break;
        case Flight::Mode::Hold:      what = "holding height"; colour = green;  break;
        case Flight::Mode::Landing:   what = "landing";        colour = amber;  break;
        case Flight::Mode::Landed:    what = "landed";         colour = grey;   break;
        default: break;
    }
    ImGui::TextColored(f.armed() ? green : grey, "%s", f.armed() ? "ARMED" : "disarmed");
    ImGui::SameLine(120 * fonts().scale);
    ImGui::TextColored(colour, "%s", what);

    if (!f.height_estimator().ready()) {
        ImGui::TextDisabled("waiting for the barometer to settle");
    } else {
        // The drone's height is measured from WHERE IT WAS SWITCHED ON, because that is where its
        // barometer learned its reference. A real one does exactly the same.
        ImGui::Text("%.2f m", f.height_m());
        ImGui::SameLine(80);  ImGui::TextDisabled("above where it started");
        ImGui::Text("%+.2f m/s", f.climb_mps());
        ImGui::SameLine(80);  ImGui::TextDisabled("really %.2f m off the ground", truth_m);
        if (f.mode() != Flight::Mode::Stick) ImGui::TextDisabled("aiming for %.1f m", f.height_target());
    }
    ImGui::Separator();

    static float wanted = 3.0f;
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::SliderFloat("##h", &wanted, 1.0f, 50.0f, "take off to %.0f m");
    ImGui::BeginDisabled(!f.armed());
    if (ImGui::Button("Take off", ImVec2(88, 0))) f.takeoff_to(wanted);
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Hold", ImVec2(60, 0))) f.hold_height(wanted);
    ImGui::SameLine();
    if (ImGui::Button("Land", ImVec2(60, 0))) f.land();
    ImGui::SameLine();
    if (ImGui::Button(f.armed() ? "Disarm" : "Arm", ImVec2(60, 0))) { if (f.armed()) f.disarm(); else try_arm(f); }
    ImGui::TextDisabled(!f.armed() ? "1. press Arm (or Z)" : f.waiting() ? "2. press Take off (or Z again)" : "Z and X still fly it by hand");
    ImGui::End();
}

}  // namespace gui
