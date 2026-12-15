#!/usr/bin/env python3
# piece 33: the battery. The pack holds a charge, its voltage falls as that charge runs out and sags under
# load, and a lower voltage means the motors cannot spin as fast, so the drone slowly loses its lift.
# Shipped OFF (battery.cells = 0): set it to 4 to fly with a pack.
# Safe: changes nothing unless every old text is found exactly once.
import sys, shutil
def patch(path, edits, tag="bak_piece33", done_mark=None):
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
 ('#include "cfg.h"\n', '#include "battery.h"\n#include "cfg.h"\n'),
 ("    static QuadParams from_cfg(const Cfg& c);          // old way: derived.cfg from the calculator\n",
  "    BatteryParams battery;                 // the pack (all zeros = no battery, nothing changes)\n"
  "    static QuadParams from_cfg(const Cfg& c);          // old way: derived.cfg from the calculator\n"),
 ("    std::array<double, 4> motor_w{};       // real motor speeds, rad/s\n};",
  "    std::array<double, 4> motor_w{};       // real motor speeds, rad/s\n"
  "    double charge_ah = -1;                 // what is left in the pack. -1 = not started yet, filled in on the first step\n};"),
 ("    Vec3 accel_body() const { return accel_body_; }            // what an accelerometer would read\n",
  "    Vec3 accel_body() const { return accel_body_; }            // what an accelerometer would read\n"
  "    double volts() const { return volts_; }                    // what the battery reads right now, under load\n"
  "    double amps() const { return amps_; }                      // what the four motors are drawing right now\n"),
 ("    Vec3 accel_body_;", "    Vec3 accel_body_;\n    double volts_ = 0, amps_ = 0;"),
], done_mark="BatteryParams battery")

patch("sim/quadsim/quadsim.cpp", [
 ('    if (c.has("prop.diameter_m")) {                                              // optional: no diameter = the old thrust model\n',
  '    if (c.has("battery.cells"))            p.battery.cells            = c.num("battery.cells");        // optional: no cells = no battery\n'
  '    if (c.has("battery.capacity_ah"))      p.battery.capacity_ah      = c.num("battery.capacity_ah");\n'
  '    if (c.has("battery.resistance_ohm"))   p.battery.resistance_ohm   = c.num("battery.resistance_ohm");\n'
  '    if (c.has("battery.watts_per_newton")) p.battery.watts_per_newton = c.num("battery.watts_per_newton");\n'
  '    if (p.battery.cells < 0 || p.battery.capacity_ah < 0 || p.battery.resistance_ohm < 0 || p.battery.watts_per_newton < 0)\n'
  '        throw std::runtime_error("the battery.* numbers cannot be negative");\n'
  '    if (c.has("prop.diameter_m")) {                                              // optional: no diameter = the old thrust model\n'),
 ("        d.motor_w[i] = (u[i] * p.w_max - s.motor_w[i]) / p.tau; // motor speed chases its command\n    }\n",
  "        total_thrust += T;\n    }\n"
  "    // The battery (piece 33). The four motors together need watts_per_newton watts for every newton they\n"
  "    // are making. Pulling those watts out of the pack drops its voltage, and a motor fed less voltage cannot\n"
  "    // spin as fast: its top speed falls in step with the voltage. So a tired pack flies like a heavier drone.\n"
  "    double volt_scale = 1;\n"
  "    if (p.battery.on()) {\n"
  "        const double watts = p.battery.watts_per_newton * total_thrust;\n"
  "        double v = 0, a = 0;\n"
  "        battery::draw(p.battery, std::max(0.0, s.charge_ah), watts, &v, &a);\n"
  "        volt_scale = v / p.battery.full_volts();\n"
  "        d.charge_ah = -a / 3600.0;                              // amps for one second take away that many amp-SECONDS\n"
  "    }\n"
  "    for (int i = 0; i < 4; ++i)\n"
  "        d.motor_w[i] = (u[i] * p.w_max * volt_scale - s.motor_w[i]) / p.tau;   // motor speed chases its command\n"),
 ("    Vec3 force_body{0, 0, 0}, torque{0, 0, 0};\n    // The propeller as a disc (piece 32).",
  "    Vec3 force_body{0, 0, 0}, torque{0, 0, 0};\n    double total_thrust = 0;\n    // The propeller as a disc (piece 32)."),
 ("    s.pos = s.pos + d.pos*h;  s.vel = s.vel + d.vel*h;  s.omega = s.omega + d.omega*h;\n",
  "    s.pos = s.pos + d.pos*h;  s.vel = s.vel + d.vel*h;  s.omega = s.omega + d.omega*h;\n"
  "    s.charge_ah += d.charge_ah*h;\n"),
 ("void QuadSim::step(const std::array<double, 4>& u, double dt) {\n    Vec3 a1, a2, a3, a4;\n",
  "void QuadSim::step(const std::array<double, 4>& u, double dt) {\n"
  "    if (s.charge_ah < 0) s.charge_ah = p_.battery.capacity_ah;      // first step: the pack starts full\n"
  "    Vec3 a1, a2, a3, a4;\n"),
 ("    for (int i = 0; i < 4; ++i)\n        k.motor_w[i] = (k1.motor_w[i] + 2*k2.motor_w[i] + 2*k3.motor_w[i] + k4.motor_w[i]) / 6;\n",
  "    for (int i = 0; i < 4; ++i)\n        k.motor_w[i] = (k1.motor_w[i] + 2*k2.motor_w[i] + 2*k3.motor_w[i] + k4.motor_w[i]) / 6;\n"
  "    k.charge_ah = (k1.charge_ah + 2*k2.charge_ah + 2*k3.charge_ah + k4.charge_ah) / 6;\n"),
], done_mark="p.battery.on()")

patch("libs/vehicle_check.h", [
 ('    // ---- the propeller as a disc (optional line) ----\n',
  '    // ---- the battery (optional lines) ----\n'
  '    for (const char* k : {"battery.cells", "battery.capacity_ah", "battery.resistance_ohm", "battery.watts_per_newton"})\n'
  '        if (c.has(k) && c.num(k) < 0) err(std::string(k) + " cannot be negative");\n'
  '    if (c.has("battery.cells")) {\n'
  '        const double n = c.num("battery.cells");\n'
  '        if (n > 0 && n != std::floor(n)) err("battery.cells is " + fmt(n) + ": a pack has a whole number of cells");\n'
  '        if (n > 14) warn("battery.cells is " + fmt(n) + ": that is a very big pack for a small drone");\n'
  '    }\n'
  '    if (c.has("battery.resistance_ohm") && c.num("battery.resistance_ohm") > 0.5)\n'
  '        warn("battery.resistance_ohm is " + fmt(c.num("battery.resistance_ohm")) + " ohm: a healthy pack is more like 0.01 to 0.1");\n'
  '\n'
  '    // ---- the propeller as a disc (optional line) ----\n'),
], done_mark="battery.cells")

patch("config/vehicle.cfg", [
 ("# Piece 32: the propeller as a disc.",
  "# Piece 33: the battery. OFF as shipped: set battery.cells to 4 (or whatever your pack is) to switch it on.\n"
  "# With a battery fitted the pack sags under load and empties as you fly, so the throttle that holds a hover\n"
  "# keeps creeping up and in the end the drone cannot stay in the air. That also means there is no longer ONE\n"
  "# hover throttle, which is why this is off until you ask for it.\n"
  "# watts_per_newton is the whole chain (ESC, motor, propeller): an ideal propeller this size would need about\n"
  "# 5 W per newton, and real ones are roughly two and a half times worse. Measure yours with a power meter.\n"
  "battery.cells            = 0           # cells in series. 0 = no battery. 4S = 16.8 V full, 14.8 V nominal\n"
  "battery.capacity_ah      = 5.0         # how much a full pack holds, amp hours (5000 mAh = 5.0)\n"
  "battery.resistance_ohm   = 0.03        # the pack's own resistance: this is what makes the voltage sag\n"
  "battery.watts_per_newton = 12          # watts needed per newton of thrust\n"
  "\n"
  "# Piece 32: the propeller as a disc."),
], done_mark="battery.cells")

patch("CMakeLists.txt", [
 ("quad_test(test_prop quadsim)", "quad_test(test_prop quadsim)\nquad_test(test_battery quadsim)"),
], done_mark="test_battery")

# --- hover throttle also knows how full the battery is -----------------------------------------------
# A pack sags under load, so even a FULL battery gives the motors a little less than their bench top speed,
# and an emptier one gives less still. Asking for "the hover throttle" now means "at this height, with the
# pack this full". At hover the thrust is known (it equals the weight), so the sag can be worked out exactly.
patch("sim/quadsim/quadsim.h", [
 ("double hover_throttle(const QuadParams& p, double height_m = 0);",
  "// charge_ah below 0 means a full pack.\ndouble hover_throttle(const QuadParams& p, double height_m = 0, double charge_ah = -1);"),
 ("double hover_throttle(const Cfg& c, double height_m = 0);",
  "double hover_throttle(const Cfg& c, double height_m = 0, double charge_ah = -1);"),
], done_mark="charge_ah = -1);")

patch("sim/quadsim/quadsim.cpp", [
 ("double hover_throttle(const QuadParams& p, double height_m) {\n"
  "    const double G = 9.80665;\n"
  "    double kT = p.kT;\n",
  "double hover_throttle(const QuadParams& p, double height_m, double charge_ah) {\n"
  "    const double G = 9.80665;\n"
  "    double kT = p.kT;\n"),
 ("    return std::sqrt(p.mass * G / (4.0 * kT)) / p.w_max;         // 4 * kT * (u * w_max)^2 = m * g\n",
  "    double w_max = p.w_max;\n"
  "    if (p.battery.on()) {                                        // a sagging pack cannot spin the motors to their bench top speed\n"
  "        const double q = charge_ah < 0 ? p.battery.capacity_ah : charge_ah;\n"
  "        double v = 0, a = 0;\n"
  "        battery::draw(p.battery, q, p.battery.watts_per_newton * p.mass * G, &v, &a);   // at a hover the thrust IS the weight\n"
  "        w_max *= v / p.battery.full_volts();\n"
  "    }\n"
  "    return std::sqrt(p.mass * G / (4.0 * kT)) / w_max;           // 4 * kT * (u * w_max)^2 = m * g\n"),
 ("double hover_throttle(const Cfg& c, double height_m) {\n",
  "double hover_throttle(const Cfg& c, double height_m, double charge_ah) {\n"),
 ("    return hover_throttle(QuadParams::from_cfg(c), height_m);\n",
  "    return hover_throttle(QuadParams::from_cfg(c), height_m, charge_ah);\n"),
], done_mark="double charge_ah) {")

# --- starting already in trim -------------------------------------------------------------------------
# set_motor_speed_to(u) means "start with the motors already spinning at command u". With a battery fitted
# the command u no longer reaches u * w_max, because the pack sags, so starting at the bench speed would
# kick the drone upwards for the first fraction of a second. It now starts at the speed the pack allows.
patch("sim/quadsim/quadsim.cpp", [
 ("void QuadSim::set_motor_speed_to(double u) { for (auto& w : s.motor_w) w = u * p_.w_max; }\n",
  "void QuadSim::set_motor_speed_to(double u) {\n"
  "    double scale = 1;\n"
  "    if (p_.battery.on()) {\n"
  "        if (s.charge_ah < 0) s.charge_ah = p_.battery.capacity_ah;\n"
  "        double v = 0, a = 0;\n"
  "        battery::draw(p_.battery, s.charge_ah, p_.battery.watts_per_newton * p_.mass * 9.80665, &v, &a);\n"
  "        scale = v / p_.battery.full_volts();        // the sag at a hover: close enough to start a run with\n"
  "    }\n"
  "    for (auto& w : s.motor_w) w = u * p_.w_max * scale;\n"
  "}\n"),
], done_mark="close enough to start a run with")

# --- the readouts: what the pack is doing right now ----------------------------------------------------
# volts() and amps() have to come from the same sums the physics uses, not a second guess, so deriv() hands
# them out on the last call of the step (the one that already works out the end-of-step acceleration).
patch("sim/quadsim/quadsim.cpp", [
 ("QuadState deriv(const QuadParams& p, const QuadState& s, const std::array<double, 4>& u, Vec3* acc_world) {",
  "QuadState deriv(const QuadParams& p, const QuadState& s, const std::array<double, 4>& u, Vec3* acc_world,\n"
  "                double* volts_out = nullptr, double* amps_out = nullptr) {"),
 ("        battery::draw(p.battery, std::max(0.0, s.charge_ah), watts, &v, &a);\n",
  "        battery::draw(p.battery, std::max(0.0, s.charge_ah), watts, &v, &a);\n"
  "        if (volts_out) *volts_out = v;\n"
  "        if (amps_out) *amps_out = a;\n"),
 ("    deriv(p_, s, u, &a_end);                                  // acceleration at the END of the step\n",
  "    volts_ = battery::resting_volts(p_.battery, std::max(0.0, s.charge_ah));   // with the motors off this is all there is\n"
  "    amps_ = 0;\n"
  "    deriv(p_, s, u, &a_end, &volts_, &amps_);                 // acceleration, volts and amps at the END of the step\n"),
], done_mark="volts_out = nullptr")
