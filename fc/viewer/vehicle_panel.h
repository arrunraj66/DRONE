// vehicle_panel.h: the Vehicle panel (Dear ImGui): readout cards on top, sliders below. Piece 30b.
#pragma once
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include "gui.h"
#include "vehicle_knobs.h"
#include "wind.h"

namespace gui {

// What the drone is doing right now, for the panel to show. All of it comes straight from the simulator.
struct Live {
    double volts = 0, amps = 0;          // what the battery reads, and what the motors are pulling out of it
    double charge_ah = 0, capacity_ah = 0;   // what is left in the pack, and what it holds when full
};

// What the Vehicle panel tells the viewer after one frame.
struct Event {
    const double* changed = nullptr;     // the knob that was just moved (nullptr: nothing moved)
    bool released = false;               // true on the frame the mouse lets go of it (good moment to print a line)
    bool reset = false;                  // the "Back to file" button was pressed
    bool weather_touched = false;        // a wind slider moved: no restart needed, the air can change mid-flight
};

// one knob: a name above, a slider below. The name turns amber when the value differs from the file's drone.
inline void knob(Event& ev, const char* name, double* v, double file_v, double lo, double hi, const char* fmt) {
    const bool differs = std::fabs(*v - file_v) > 1e-9 * std::max(1.0, std::fabs(file_v));
    ImGui::PushStyleColor(ImGuiCol_Text, differs ? ImVec4(1.00f, 0.71f, 0.33f, 1) : ImVec4(0.55f, 0.58f, 0.63f, 1));
    ImGui::TextUnformatted(name);
    ImGui::PopStyleColor();
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::PushID(v);
    const bool moved = ImGui::SliderScalar("##s", ImGuiDataType_Double, v, &lo, &hi, fmt, ImGuiSliderFlags_AlwaysClamp);
    const bool done = ImGui::IsItemDeactivatedAfterEdit();
    ImGui::PopID();
    if (moved || done) { ev.changed = v;  ev.released = done; }
}

// a big number with a small name under it
inline void card(const char* name, const char* value, const ImVec4& colour) {
    ImGui::BeginGroup();
#if IMGUI_VERSION_NUM >= 19200
    ImGui::PushFont(gui::fonts().title, ImGui::GetStyle().FontSizeBase * 1.45f);
    ImGui::TextColored(colour, "%s", value);
    ImGui::PopFont();
#else
    ImGui::SetWindowFontScale(1.5f);
    ImGui::TextColored(colour, "%s", value);
    ImGui::SetWindowFontScale(1.0f);
#endif
    ImGui::TextDisabled("%s", name);
    ImGui::EndGroup();
}

// the Vehicle panel: readout cards on top, sliders below. k = the numbers now, file = the numbers of vehicle.cfg.
inline Event vehicle_panel(VehicleKnobs& k, const VehicleKnobs& file, double hover_throttle, const Live& live = Live{},
                           WindParams* weather = nullptr, Vec3 gust_now = Vec3{0, 0, 0}) {
    Event ev;
    const ImGuiIO& io = ImGui::GetIO();
    if (!panel_begin("VEHICLE", ImVec2(io.DisplaySize.x - 24, top_margin()), ImVec2(1, 0), 340)) { ImGui::End();  return ev; }

    const double tw = 4 * k.max_thrust_n / (k.mass_kg * 9.80665);
    char a[32], b[32];
    std::snprintf(a, sizeof a, "%.2f", tw);
    std::snprintf(b, sizeof b, "%.0f %%", hover_throttle * 100);
    const ImVec4 green(0.24f, 0.86f, 0.59f, 1), red(1.0f, 0.42f, 0.42f, 1), white(0.90f, 0.92f, 0.94f, 1);
    card("thrust / weight", a, tw >= 1 ? green : red);
    ImGui::SameLine(160 * fonts().scale);
    card("hover throttle", b, white);
    if (tw < 1) ImGui::TextColored(red, "Cannot lift off");
    else        ImGui::TextColored(green, "Can lift off");
    if (k.batt_cells > 0 && live.capacity_ah > 0) {        // the pack, live, where it can always be seen
        const double left = 100 * live.charge_ah / live.capacity_ah;
        const bool flat = left < 20 || live.volts < k.batt_cells * 4.2 * 0.78;
        ImGui::Separator();
        ImGui::TextColored(flat ? red : white, "%.1f V   %.1f A   %.0f %% left", live.volts, live.amps, left);
        ImGui::ProgressBar((float)(left / 100), ImVec2(-FLT_MIN, 6), "");
        if (live.amps > 0.01) ImGui::TextDisabled("about %.0f min left at this rate", 60 * live.charge_ah / live.amps);
    }
    ImGui::Separator();

    knob(ev, "Arm length",          &k.arm_m,        file.arm_m,        0.05, 0.80, "%.3f m");
    knob(ev, "Weight",              &k.mass_kg,      file.mass_kg,      0.20, 10.0, "%.2f kg");
    knob(ev, "Max rpm",             &k.max_rpm,      file.max_rpm,      2000, 30000, "%.0f rpm");
    knob(ev, "Max thrust per motor", &k.max_thrust_n, file.max_thrust_n, 2.0, 60.0, "%.1f N");
    if (ImGui::CollapsingHeader("Battery")) {
        bool fitted = k.batt_cells > 0;
        if (ImGui::Checkbox("Fit a pack", &fitted)) {
            k.batt_cells = fitted ? (file.batt_cells > 0 ? file.batt_cells : 4) : 0;
            ev.changed = &k.batt_cells;  ev.released = true;
        }
        if (fitted) {
            knob(ev, "Cells in series",   &k.batt_cells,            file.batt_cells,            1, 12, "%.0f S");
            knob(ev, "Capacity",          &k.batt_capacity_ah,      file.batt_capacity_ah,      0.5, 30, "%.1f Ah");
            knob(ev, "Pack resistance",   &k.batt_resistance_ohm,   file.batt_resistance_ohm,   0.0, 0.3, "%.3f ohm");
            knob(ev, "Watts per newton",  &k.batt_watts_per_newton, file.batt_watts_per_newton, 3, 40, "%.0f W/N");
        } else {
            ImGui::TextDisabled("no pack: endless power, and one hover throttle for ever");
        }
    }
    if (ImGui::CollapsingHeader("Drag")) {
        knob(ev, "Body drag area",  &k.drag_body_cda, file.drag_body_cda, 0.0, 0.5, "%.3f m2");
        knob(ev, "Rotor drag",      &k.drag_rotor,    file.drag_rotor,    0.0, 3.0, "%.2f N per m/s");
        knob(ev, "Turning drag",    &k.drag_rot,      file.drag_rot,      0.0, 0.1, "%.3f");
    }
    if (weather && ImGui::CollapsingHeader("Weather")) {
        Event wev;                                           // the wind is not part of the drone, so it gets its own
        knob(wev, "Wind speed",     &weather->speed_mps,  0, 0, 25, "%.1f m/s");
        knob(wev, "Blowing from",   &weather->from_deg,   0, 0, 360, "%.0f deg");
        knob(wev, "Gusts",          &weather->gust_mps,   0, 0, 15, "%.1f m/s");
        knob(wev, "Gust length",    &weather->gust_time_s, 2.0, 0.2, 10, "%.1f s");
        if (wev.changed) ev.weather_touched = true;
        const double g = std::sqrt(gust_now.x * gust_now.x + gust_now.y * gust_now.y + gust_now.z * gust_now.z);
        if (weather->on()) ImGui::TextDisabled("gusting %.1f m/s right now", g);
        else               ImGui::TextDisabled("still air");
    }
    ImGui::Spacing();
    if (ImGui::Button("Back to file")) ev.reset = true;
    ImGui::End();
    return ev;
}

}  // namespace gui
