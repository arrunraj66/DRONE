// safety.h: what a pilot needs before and during a flight.
//   * PRE-FLIGHT   a checklist (sensors, level, still, GPS, compass, battery). ARM is refused until every line is green.
//                  The flight code already checks the first six in a fixed order; this shows them, and adds the battery.
//   * FAILSAFES    the flight code lands on a critical battery, flies home when the ground station goes silent and
//                  holds at the fence. Here it is told the battery level and the link age every frame, a failsafe
//                  raises an alarm (red flashing frame + toast), and "simulate link loss" lets you test it safely.
//   * BENCH MODE   an explicit override for work on the ground (the check list stays visible but does not block).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "flight.h"
#include "gui.h"
#include "beep.h"
#include "ui_kit.h"

namespace gui {

struct Safety {
    double batt_pct = -1;           // -1 = no battery in the model (nothing to check)
    bool bench = false;             // arm even if the list is not green
    bool link_lost = false;         // test: pretend the ground station has gone silent
    double link_age_s = 0;          // grows while link_lost
    long seen_serial = 0;           // failsafe events already shown
    float alarm = 0;                // 0..1, decays: how strongly the red frame shows
    std::string alarm_text;
    float alarm_hold = 0;           // seconds the alarm text stays after the event
    bool refused = false;           // last arm attempt was refused (flashes the list)
};
inline Safety& safety() { static Safety s;  return s; }

struct CheckItem {
    const char* name;
    int state;                      // 0 not yet checked, 1 passed, 2 failed
    std::string detail;
};

// The checklist, in the order the flight code tests it. The first failing item stops the rest ("not yet checked").
inline std::vector<CheckItem> preflight(const Flight& f) {
    using AC = Flight::ArmCheck;
    const AC first = f.check_arm();
    // the check order, mapped to the lines shown
    struct Row { const char* name;  AC fail_a, fail_b;  const char* ok; };
    static const Row rows[] = {
        {"Gyro + accel", AC::NoImu,      AC::NoImu,      "ready"},
        {"Barometer",            AC::NoBaro,     AC::NoBaro,     "ready"},
        {"Level",                AC::NotLevel,   AC::NotLevel,   "within 20 deg"},
        {"Standing still",       AC::Moving,     AC::Moving,     "no rotation"},
        {"GPS fix",              AC::NoGps,      AC::NoGps,      "healthy"},
        {"Compass",              AC::NoCompass,  AC::CompassOff, "agrees with the gyro"},
    };
    std::vector<CheckItem> out;
    bool reached_fail = false;
    for (const Row& r : rows) {
        CheckItem it{r.name, 0, "waiting"};
        if (first == AC::Ok) { it.state = 1;  it.detail = r.ok; }
        else if (first == r.fail_a || first == r.fail_b) { it.state = 2;  it.detail = Flight::arm_check_text(first);  reached_fail = true; }
        else if (!reached_fail) { it.state = 1;  it.detail = r.ok; }
        out.push_back(it);
    }
    // battery: only when the model has one
    const Safety& s = safety();
    CheckItem b{"Battery", 0, "no battery in this model"};
    if (s.batt_pct >= 0) {
        const double need = std::max(f.params().batt_low_pct, f.params().batt_crit_pct + 5);
        char t[64];
        if (s.batt_pct < need) { b.state = 2;  std::snprintf(t, sizeof t, "%.0f %% (needs at least %.0f %%)", s.batt_pct, need); }
        else                   { b.state = 1;  std::snprintf(t, sizeof t, "%.0f %%", s.batt_pct); }
        b.detail = t;
    } else b.state = 1;
    out.push_back(b);
    return out;
}

inline bool preflight_ok(const std::vector<CheckItem>& v) {
    for (const CheckItem& i : v) if (i.state == 2 || i.state == 0) return false;
    return true;
}

// Arm if the list is green (or bench mode is on). Says why not.
inline bool try_arm(Flight& f) {
    Safety& s = safety();
    const auto list = preflight(f);
    if (!s.bench && !preflight_ok(list)) {
        std::string why = "refused";
        for (const CheckItem& i : list) if (i.state == 2) { why = std::string(i.name) + ": " + i.detail;  break; }
        toast("Arm refused. " + why, Level::Error);
        s.refused = true;
        return false;
    }
    f.arm();
    s.refused = false;
    return true;
}

// Every frame: tell the flight code what only the host knows, and watch for failsafe events.
inline void safety_tick(Flight& f, float dt) {
    Safety& s = safety();
    f.report_battery_pct(s.batt_pct);
    s.link_age_s = s.link_lost ? s.link_age_s + dt : 0;
    f.report_link_age_s(s.link_lost ? s.link_age_s : 0.0);     // 0 = "just heard", so the failsafe re-arms when the link returns
    if (f.failsafe_serial() != s.seen_serial) {
        s.seen_serial = f.failsafe_serial();
        s.alarm_text = f.failsafe_text() ? f.failsafe_text() : "failsafe";
        s.alarm = 1;  s.alarm_hold = 6;
        toast("FAILSAFE: " + s.alarm_text, Level::Error);
        if (settings().sound) beep::alarm(ImGui::GetTime());
    }
    if (s.alarm_hold > 0) { s.alarm_hold -= dt;  if (settings().sound) beep::alarm(ImGui::GetTime()); }       // keeps beeping (every 2.5 s) while the alarm shows
    else s.alarm = std::max(0.0f, s.alarm - dt * 0.5f);
    // low battery warning (once per crossing)
    static bool low = false;                 // must stay low for a second, so the first frames of a run cannot trigger it
    static float low_s = 0;
    const bool now_low = s.batt_pct >= 0 && s.batt_pct < f.params().batt_low_pct;
    low_s = now_low ? low_s + dt : 0;
    if (low_s > 1.0f && !low) { toast("Battery low", Level::Warn);  low = true; }
    if (!now_low) low = false;
}

// The red frame and the banner. Draw on the foreground list so it sits over everything.
inline void alarm_overlay(float W, float H) {
    Safety& s = safety();
    if (s.alarm <= 0.01f) return;
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    const float pulse = settings().motion ? 0.55f + 0.45f * std::sin((float)ImGui::GetTime() * 7.0f) : 1.0f;
    const float a = s.alarm * pulse;
    const ImVec4& r = col().red;
    const ImU32 c = ImGui::GetColorU32(ImVec4(r.x, r.y, r.z, 0.85f * a));
    const float t = 6 * fonts().scale;
    dl->AddRect(ImVec2(t / 2, t / 2), ImVec2(W - t / 2, H - t / 2), c, 0.0f, 0, t);
    const char* txt = s.alarm_text.c_str();
    ImGui::PushFont(fonts().title, ImGui::GetStyle().FontSizeBase * 1.3f);
    const ImVec2 sz = ImGui::CalcTextSize(txt);
    const float pad = 14 * fonts().scale, x = (W - sz.x) / 2, y = H - 90 * fonts().scale;
    dl->AddRectFilled(ImVec2(x - pad, y - pad / 2), ImVec2(x + sz.x + pad, y + sz.y + pad / 2),
                      ImGui::GetColorU32(ImVec4(0.12f, 0.02f, 0.03f, 0.9f * s.alarm)), 4);
    dl->AddRect(ImVec2(x - pad, y - pad / 2), ImVec2(x + sz.x + pad, y + sz.y + pad / 2), c, 4.0f, 0, 2.0f);
    dl->AddText(ImVec2(x, y), ImGui::GetColorU32(ImVec4(1, 0.85f, 0.85f, s.alarm)), txt);
    ImGui::PopFont();
}

// The panel: checklist, bench switch, failsafe test.
inline void preflight_panel(Flight& f) {
    Safety& s = safety();
    if (!panel_begin("PRE-FLIGHT", ImVec2(24, top_margin() + 232 * fonts().scale), ImVec2(0, 0), 340)) { ImGui::End();  return; }
    const auto list = preflight(f);
    const bool ok = preflight_ok(list);
    for (const CheckItem& i : list) {
        const ImVec4 c = i.state == 1 ? col().green : i.state == 2 ? col().red : ImVec4(0.55f, 0.58f, 0.63f, 1);
        ImGui::TextColored(c, "%s", i.state == 1 ? "OK " : i.state == 2 ? "NO " : "-- ");
        ImGui::SameLine();
        ImGui::Text("%s", i.name);
        ImGui::SameLine(170 * fonts().scale);
        ImGui::TextColored(c, "%s", i.detail.c_str());
    }
    ImGui::Separator();
    if (f.armed()) ImGui::TextColored(col().amber, "ARMED");
    else ImGui::TextColored(ok ? col().green : col().red, "%s", ok ? "READY TO ARM" : (s.bench ? "NOT READY (bench override on)" : "NOT READY: arm is blocked"));
    ImGui::Checkbox("Bench mode (arm anyway)", &s.bench);
    ImGui::Separator();
    heading("FAILSAFE TEST");
    ImGui::Checkbox("Simulate link loss", &s.link_lost);
    if (s.link_lost) ImGui::TextDisabled("silent for %.0f s, flies home at %.0f s", s.link_age_s, f.params().link_fs_s);
    ImGui::TextDisabled("battery low %.0f %% / critical %.0f %%", f.params().batt_low_pct, f.params().batt_crit_pct);
    ImGui::TextDisabled("fence %.0f m radius, %.0f m high", f.params().fence_radius, f.params().fence_alt);
    ImGui::End();
}

}  // namespace gui
