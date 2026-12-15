#!/usr/bin/env python3
# piece 34: wind and gusts. Everything aerodynamic now works on how fast the drone moves THROUGH THE AIR,
# not over the ground. With no wind set, the two are the same and nothing changes at all.
# Safe: changes nothing unless every old text is found exactly once.
import sys, shutil
def patch(path, edits, tag="bak_piece34", done_mark=None):
    s = open(path).read()
    if done_mark and done_mark in s:
        print(path, ": already applied, skipped"); return
    for old, new in edits:
        n = s.count(old)
        if n != 1:
            print(path, ": expected 1 match, found", n, "for:", old[:60].replace("\n", " ")); sys.exit(1)
    for old, new in edits: s = s.replace(old, new)
    shutil.copy(path, path + "." + tag)
    open(path, "w").write(s)
    print(path, ": patched (backup", path + "." + tag + ")")

patch("sim/quadsim/quadsim.h", [
 ('#include "battery.h"\n', '#include "battery.h"\n#include "wind.h"\n'),
 ("    void step(const std::array<double, 4>& u, double dt);      // u = motor commands 0..1, one RK4 step\n",
  "    void step(const std::array<double, 4>& u, double dt);      // u = motor commands 0..1, one RK4 step\n"
  "    WindParams wind;                                           // moving air. Not from vehicle.cfg: the wind belongs to\n"
  "                                                               // the DAY, not to the drone. Set it and it blows.\n"
  "    Vec3 wind_now() const { return gusts_.velocity(wind); }    // where the air is going right now, world NED\n"),
 ("    double volts_ = 0, amps_ = 0;", "    double volts_ = 0, amps_ = 0;\n    Wind gusts_;"),
], done_mark="WindParams wind;")

patch("sim/quadsim/quadsim.cpp", [
 ("QuadState deriv(const QuadParams& p, const QuadState& s, const std::array<double, 4>& u, Vec3* acc_world,\n"
  "                double* volts_out = nullptr, double* amps_out = nullptr) {",
  "QuadState deriv(const QuadParams& p, const QuadState& s, const std::array<double, 4>& u, Vec3* acc_world,\n"
  "                double* volts_out = nullptr, double* amps_out = nullptr, Vec3 wind = Vec3{0, 0, 0}) {\n"
  "    // How fast the drone moves THROUGH THE AIR. Drag, the propellers, everything aerodynamic uses this and\n"
  "    // not the speed over the ground. Standing still in a 10 m/s wind feels exactly like flying at 10 m/s.\n"
  "    const Vec3 v_air = s.vel - wind;"),
 ("    const Vec3 v_body_air = disc ? rotate_inverse(s.q, s.vel) : Vec3{0, 0, 0};",
  "    const Vec3 v_body_air = disc ? rotate_inverse(s.q, v_air) : Vec3{0, 0, 0};"),
 ("        const Vec3 vb = rotate_inverse(s.q, s.vel);\n",
  "        const Vec3 vb = rotate_inverse(s.q, v_air);\n"),
 ("        const double speed = std::sqrt(s.vel.x * s.vel.x + s.vel.y * s.vel.y + s.vel.z * s.vel.z);\n"
  "        a = a - s.vel * (0.5 * AIR_DENSITY * p.drag_body_cda * speed / p.mass);\n",
  "        const double speed = std::sqrt(v_air.x * v_air.x + v_air.y * v_air.y + v_air.z * v_air.z);\n"
  "        a = a - v_air * (0.5 * AIR_DENSITY * p.drag_body_cda * speed / p.mass);\n"),
 ("    if (s.charge_ah < 0) s.charge_ah = p_.battery.capacity_ah;      // first step: the pack starts full\n"
  "    Vec3 a1, a2, a3, a4;\n"
  "    QuadState k1 = deriv(p_, s, u, &a1);\n"
  "    QuadState k2 = deriv(p_, advance(s, k1, dt/2), u, &a2);\n"
  "    QuadState k3 = deriv(p_, advance(s, k2, dt/2), u, &a3);\n"
  "    QuadState k4 = deriv(p_, advance(s, k3, dt),   u, &a4);\n",
  "    if (s.charge_ah < 0) s.charge_ah = p_.battery.capacity_ah;      // first step: the pack starts full\n"
  "    const Vec3 air = wind_now();          // the air is held still for the whole step: all four RK4 tries must agree\n"
  "    Vec3 a1, a2, a3, a4;\n"
  "    QuadState k1 = deriv(p_, s, u, &a1, nullptr, nullptr, air);\n"
  "    QuadState k2 = deriv(p_, advance(s, k1, dt/2), u, &a2, nullptr, nullptr, air);\n"
  "    QuadState k3 = deriv(p_, advance(s, k2, dt/2), u, &a3, nullptr, nullptr, air);\n"
  "    QuadState k4 = deriv(p_, advance(s, k3, dt),   u, &a4, nullptr, nullptr, air);\n"),
 ("    deriv(p_, s, u, &a_end, &volts_, &amps_);                 // acceleration, volts and amps at the END of the step\n",
  "    deriv(p_, s, u, &a_end, &volts_, &amps_, air);            // acceleration, volts and amps at the END of the step\n"
  "    gusts_.update(wind, dt);                                  // and the gusts move on one step\n"),
], done_mark="v_air")

patch("CMakeLists.txt", [
 ("quad_test(test_battery quadsim)", "quad_test(test_battery quadsim)\nquad_test(test_wind quadsim)"),
], done_mark="test_wind")

# --- a Weather section in the Vehicle panel ------------------------------------------------------------
# Wind belongs to the day, not to the drone, so it is NOT one of the vehicle knobs and changing it does not
# restart the flight. You can turn the wind up while the drone is in the air and watch it get pushed about.
patch("viewer/vehicle_panel.h", [
 ('#include "vehicle_knobs.h"\n', '#include "vehicle_knobs.h"\n#include "wind.h"\n'),
 ("    bool reset = false;                  // the \"Back to file\" button was pressed\n",
  "    bool reset = false;                  // the \"Back to file\" button was pressed\n"
  "    bool weather_touched = false;        // a wind slider moved: no restart needed, the air can change mid-flight\n"),
 ("inline Event vehicle_panel(VehicleKnobs& k, const VehicleKnobs& file, double hover_throttle, const Live& live = Live{}) {",
  "inline Event vehicle_panel(VehicleKnobs& k, const VehicleKnobs& file, double hover_throttle, const Live& live = Live{},\n"
  "                           WindParams* weather = nullptr, Vec3 gust_now = Vec3{0, 0, 0}) {"),
 ('    ImGui::Spacing();\n    if (ImGui::Button("Back to file")) ev.reset = true;\n',
  '    if (weather && ImGui::CollapsingHeader("Weather")) {\n'
  '        Event wev;                                           // the wind is not part of the drone, so it gets its own\n'
  '        knob(wev, "Wind speed",     &weather->speed_mps,  0, 0, 25, "%.1f m/s");\n'
  '        knob(wev, "Blowing from",   &weather->from_deg,   0, 0, 360, "%.0f deg");\n'
  '        knob(wev, "Gusts",          &weather->gust_mps,   0, 0, 15, "%.1f m/s");\n'
  '        knob(wev, "Gust length",    &weather->gust_time_s, 2.0, 0.2, 10, "%.1f s");\n'
  '        if (wev.changed) ev.weather_touched = true;\n'
  '        const double g = std::sqrt(gust_now.x * gust_now.x + gust_now.y * gust_now.y + gust_now.z * gust_now.z);\n'
  '        if (weather->on()) ImGui::TextDisabled("gusting %.1f m/s right now", g);\n'
  '        else               ImGui::TextDisabled("still air");\n'
  '    }\n'
  '    ImGui::Spacing();\n    if (ImGui::Button("Back to file")) ev.reset = true;\n'),
], done_mark="weather_touched")

patch("viewer/flight_viewer.cpp", [
 ("            const gui::Event ev = gui::vehicle_panel(knobs, knobs_file, fp.hover_throttle, live);",
  "            const gui::Event ev = gui::vehicle_panel(knobs, knobs_file, fp.hover_throttle, live,\n"
  "                                                     &weather, hal->sim().wind_now() - steady_wind(weather));\n"
  "            if (ev.weather_touched) hal->sim().wind = weather;     // the air can change without restarting the flight"),
 ("    double cam_dist = 1.4;",
  "    WindParams weather;                             // the day's wind. Not part of the drone, so it is not in vehicle.cfg\n"
  "    auto steady_wind = [](const WindParams& w) {    // the steady part alone, so the panel can show the gust on its own\n"
  "        const double r = w.from_deg * 3.14159265358979 / 180.0;\n"
  "        return Vec3{-w.speed_mps * std::cos(r), -w.speed_mps * std::sin(r), 0};\n"
  "    };\n"
  "    double cam_dist = 1.4;"),
 ("        hal = std::make_unique<HalSim>(qp, rs);\n",
  "        hal = std::make_unique<HalSim>(qp, rs);\n"
  "        hal->sim().wind = weather;                  // a restart keeps the weather you set\n"),
], done_mark="WindParams weather;")
