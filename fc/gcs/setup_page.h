// setup_page.h: the SETUP page of the ground station (piece M7): the "before you fly" checklist, the six safety numbers with a sentence that says what
// each one does, and a "sit still" test of the attitude estimate. The calibration wizards are in calib_tab.h, the voice settings below.
// The radio needs the real board: the page says so.
#pragma once
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <string>
#include "param_info.h"
#include "preflight.h"
#include "mav_gcs.h"
#include "gcs_shell.h"
#include "sensor_panel.h"
#include "calib_tab.h"
#include "voice.h"

namespace setupui {

struct State {
    preflight::StillTest still;
    sensorui::State sens;                                 // the graphs of the Sensors tab
    calibui::State cal;                                   // the calibration wizards
    std::string active;  float live = 0;                  // the failsafe slider being dragged
};

inline const ParamEntry* find_param(const GcsLink& link, const char* name) {
    for (const ParamEntry& p : link.params()) if (p.name == name) return &p;
    return nullptr;
}
inline float param_or(const GcsLink& link, const char* name, float dflt) { const ParamEntry* p = find_param(link, name);  return p ? p->value : dflt; }
inline ImVec4 level_color(preflight::Level l) { return l == preflight::Level::Ok ? gui::col().green : l == preflight::Level::Warn ? gui::col().amber : gui::col().red; }

inline void checklist_tab(GcsLink& link, const VehicleState& s, bool ok) {
    preflight::Input in;
    in.seen = s.seen;  in.link_ok = ok;  in.gps_ok = s.gps_ok;  in.baro_ok = s.baro_ok;  in.prearm_ok = s.prearm_ok;  in.armed = s.armed;  in.have_home = s.have_home;
    in.volts = s.volts;  in.remaining_pct = s.remaining_pct;
    const auto v = preflight::checklist(in, param_or(link, "BATT_LOW_PCT", 20), param_or(link, "BATT_CRIT_PCT", 10));
    const bool rdy = preflight::ready(v);
    ImGui::TextColored(rdy ? gui::col().green : gui::col().red, rdy ? "READY: nothing red" : "NOT READY: fix the red lines");
    ImGui::TextDisabled("%d green, %d amber, %d red.  Amber means: allowed, but know what you are doing.", preflight::count(v, preflight::Level::Ok), preflight::count(v, preflight::Level::Warn), preflight::count(v, preflight::Level::Bad));
    ImGui::Separator();
    if (ImGui::BeginTable("##chk", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("what", ImGuiTableColumnFlags_WidthFixed, 110.0f);  ImGui::TableSetupColumn("state");
        for (const preflight::Line& l : v) {
            ImGui::TableNextRow();  ImGui::TableNextColumn();  ImGui::TextColored(level_color(l.level), "%s", l.what.c_str());
            ImGui::TableNextColumn();  ImGui::TextWrapped("%s", l.text.c_str());
        }
        ImGui::EndTable();
    }
}

inline void failsafe_row(State& st, GcsLink& link, bool ok, const char* name, const char* label) {
    const parinfo::Info* in = parinfo::find(name);
    const ParamEntry* e = find_param(link, name);
    ImGui::PushID(name);
    ImGui::TextColored(gui::col().cyan, "%s", label);  ImGui::SameLine();  ImGui::TextDisabled("(%s)", name);
    if (!in || !e) { ImGui::TextDisabled("not reported by the drone yet");  ImGui::PopID();  return; }
    if (st.active != name) st.live = e->value;
    ImGui::BeginDisabled(!ok);
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::SliderFloat("##v", &st.live, (float)in->lo, (float)in->hi, (std::string("%.0f ") + in->unit + "   (0 = off)").c_str());
    if (ImGui::IsItemActive()) st.active = name;
    if (ImGui::IsItemDeactivatedAfterEdit()) { link.set_param(name, std::round(st.live));  st.active.clear(); }
    ImGui::EndDisabled();
    const float shown = st.active == name ? std::round(st.live) : e->value;
    ImGui::TextWrapped("%s", preflight::failsafe_words(name, shown).c_str());
    ImGui::Spacing();
    ImGui::PopID();
}

inline void failsafe_tab(State& st, GcsLink& link, bool ok) {
    ImGui::TextWrapped("What the drone does by itself when something goes wrong. Drag a slider and let go: the new number is sent at once. "
                       "\"Save on the drone\" on the CONFIG page makes it permanent.");
    ImGui::Separator();
    failsafe_row(st, link, ok, "GPS_FS_S", "GPS lost");
    failsafe_row(st, link, ok, "LINK_FS_S", "Ground station silent");
    failsafe_row(st, link, ok, "BATT_LOW_PCT", "Battery low (warning)");
    failsafe_row(st, link, ok, "BATT_CRIT_PCT", "Battery critical (lands)");
    failsafe_row(st, link, ok, "FENCE_RADIUS", "Fence: distance from home");
    failsafe_row(st, link, ok, "FENCE_ALT", "Fence: height");
}

inline void still_tab(State& st, const VehicleState& s, bool ok, double now) {
    const double r = s.roll * 57.29578, p = s.pitch * 57.29578, rate = std::sqrt((double)s.rollspeed * s.rollspeed + (double)s.pitchspeed * s.pitchspeed + (double)s.yawspeed * s.yawspeed) * 57.29578;
    if (st.still.active() && ok && !s.armed) st.still.add(now, r, p, rate);
    if (st.still.active() && (!ok || s.armed)) st.still.abort();
    ImGui::TextColored(gui::col().amber, "SIT STILL TEST");
    ImGui::TextWrapped("Put the drone on the ground, disarmed, and do not touch it for 10 seconds. The page watches the roll and pitch the drone reports. "
                       "A good estimate stays within 1 degree and nothing turns faster than 3 degrees per second.");
    ImGui::Text("now: roll %+.2f deg   pitch %+.2f deg   turning %.2f deg/s", r, p, rate);
    ImGui::BeginDisabled(!ok || s.armed || st.still.active());
    if (ImGui::Button("Start the 10 s test")) st.still.start(now, 10.0);
    ImGui::EndDisabled();
    if (st.still.active()) { ImGui::SameLine();  ImGui::ProgressBar((float)st.still.progress(now), ImVec2(200, 0)); }
    if (s.armed) ImGui::TextDisabled("disarm first: the motors must be off for this test");
    const std::string vd = st.still.verdict();
    ImGui::TextColored(st.still.done() ? (st.still.passed() ? gui::col().green : gui::col().red) : gui::col().text, "%s", vd.c_str());
    ImGui::Separator();
    ImGui::TextColored(gui::col().amber, "RADIO: NEEDS THE REAL BOARD");
    ImGui::TextWrapped("Radio stick calibration needs a real radio receiver; the simulator has none. Sensor calibration is on the Calibrate tab.");
    ImGui::TextWrapped("Flight modes: this drone has no mode switch to configure. Its modes are chosen by commands on the DATA and PLAN pages "
                       "(stick, hold height, take off, land, go to, mission, return home).");
}

inline void voice_tab(voice::Speaker& v) {
    ImGui::Checkbox("speak out loud", &v.on);
    if (v.program.empty()) ImGui::TextColored(gui::col().amber, "no speech program found. In a terminal: sudo apt install speech-dispatcher espeak-ng   then start gcs again");
    else ImGui::TextDisabled("speaking with %s", v.program.c_str());
    ImGui::Separator();
    ImGui::Checkbox("armed, take-off, landing, link", &v.opt.state);
    ImGui::Checkbox("height, every step", &v.opt.height);
    ImGui::SameLine();  ImGui::SetNextItemWidth(140);  ImGui::SliderFloat("##every", &v.opt.every_m, 5, 50, "%.0f m");
    ImGui::Checkbox("battery low and critical", &v.opt.battery);
    ImGui::Checkbox("waypoints, warnings and failsafes", &v.opt.messages);
    ImGui::BeginDisabled(!v.on || v.program.empty());
    if (ImGui::Button("Say a test sentence")) v.add({"ground station voice test", true});
    ImGui::EndDisabled();
    ImGui::Separator();
    ImGui::TextDisabled("last call-outs (listed even when speaking is off):");
    for (const std::string& t : v.history) ImGui::BulletText("%s", t.c_str());
}

inline void setup_page(State& st, GcsLink& link, const VehicleState& s, voice::Speaker& speaker, bool ok, double now) {
    gcsui::place("Setup", 0.0f, 0.0f, 0.62f, 1.0f);
    if (ImGui::BeginTabBar("##setup")) {
        if (ImGui::BeginTabItem("Before you fly")) { ImGui::BeginChild("##c");  checklist_tab(link, s, ok);  ImGui::EndChild();  ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Failsafes")) { ImGui::BeginChild("##f");  failsafe_tab(st, link, ok);  ImGui::EndChild();  ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Sensors")) { ImGui::BeginChild("##s");  sensorui::panel(st.sens, link, ok, (uint64_t)(now * 1e6), now);  ImGui::EndChild();  ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Calibrate")) { ImGui::BeginChild("##cal");  calibui::tab(st.cal, link, s, ok, now);  ImGui::EndChild();  ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Voice")) { ImGui::BeginChild("##voice");  voice_tab(speaker);  ImGui::EndChild();  ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Sit still")) { ImGui::BeginChild("##still");  still_tab(st, s, ok, now);  ImGui::EndChild();  ImGui::EndTabItem(); }
        ImGui::EndTabBar();
    }
    ImGui::End();
    gcsui::place("What is a failsafe?", 0.62f, 0.0f, 1.0f, 1.0f);
    {
        ImGui::TextWrapped("A failsafe is the drone's own reaction to a problem, so a bad moment does not end in a crash.");
        ImGui::Spacing();
        ImGui::BulletText("GPS lost: it lands where it is.");
        ImGui::BulletText("Ground station silent: it flies back to the launch point and lands.");
        ImGui::BulletText("Battery critical: it lands at once.");
        ImGui::BulletText("Fence: it stops at the circle or the height limit.");
        ImGui::Spacing();
        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
        ImGui::TextWrapped("Each failsafe is checked in the flight code and has its own test. The numbers here only choose how soon each one acts. "
                           "Set a number to 0 to switch that failsafe off: then the drone will not protect itself in that case.");
        ImGui::Spacing();
        ImGui::TextWrapped("The safety numbers are read from the drone: they are real, not a copy.");
        ImGui::PopStyleColor();
    }
    ImGui::End();
}

}  // namespace setupui
