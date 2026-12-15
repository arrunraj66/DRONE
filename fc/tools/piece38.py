#!/usr/bin/env python3
# piece 38: the drone flies itself up and down. A height estimator (barometer + accelerometer), a pair of
# height loops, and arm / take off / hold / land. Until now a hand had to hold the throttle.
# Safe: changes nothing unless every old text is found exactly once.
import sys, shutil
def patch(path, edits, tag="bak_piece38", done_mark=None):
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

# ---- the tests gain the path to the simulator's own config file, so they can build a barometer ----
patch("CMakeLists.txt", [
 ('  target_compile_definitions(${name} PRIVATE CFG_PATH=\\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\\")\n',
  '  target_compile_definitions(${name} PRIVATE CFG_PATH=\\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\\"\n'
  '                                                 SIM_CFG_PATH=\\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\\")\n'),
 ("quad_test(test_near_ground quadsim)",
  "quad_test(test_near_ground quadsim)\nquad_test(test_height_est hal_sim flight)\nquad_test(test_takeoff hal_sim flight)"),
], done_mark="test_takeoff")

patch("vehicle/quad/flight.h", [
 ('#include "est.h"\n', '#include "est.h"\n#include "height_ctrl.h"\n#include "height_est.h"\n'),
 ("    MixerTable      mixer;                  // how roll / pitch / yaw pushes map to the motors\n};",
  "    MixerTable      mixer;                  // how roll / pitch / yaw pushes map to the motors\n"
  "    HeightEstParams height_est;             // how high are we, and how fast are we going up\n"
  "    HeightParams    height;                 // the height-holding loops\n"
  "    bool            start_armed = true;     // older code and the tests expect the motors live from the start.\n"
  "                                            // A real flight controller sets this false and waits to be armed.\n"
  "    double          takeoff_climb = 1.5;    // m/s, how briskly it leaves the ground\n"
  "    double          land_climb    = 0.6;    // m/s, how gently it comes back down\n};"),
 ("        : p_(p), est_(p.est), att_(p.att), rate_(p.rate), throttle_(p.hover_throttle) {}",
  "        : p_(p), est_(p.est), att_(p.att), rate_(p.rate), throttle_(p.hover_throttle),\n"
  "          hgt_(p.height_est), height_(p.height), armed_(p.start_armed) { height_.reset(p.hover_throttle); }"),
 ("    void step(Hal& hal);                                   // run once per IMU sample\n"
  "    const AttitudeEstimator& estimator() const { return est_; }",
  "    // ---- height: the drone flies itself up and down, instead of a hand on the throttle ----\n"
  "    // Which of these is running decides where the throttle comes from. Roll, pitch and yaw are unaffected:\n"
  "    // whoever is flying still says which way to point.\n"
  "    enum class Mode { Stick, Hold, TakingOff, Landing, Landed };\n\n"
  "    void arm()    { armed_ = true;  height_.reset(p_.hover_throttle); }\n"
  "    void disarm() { armed_ = false;  mode_ = Mode::Stick; }\n"
  "    bool armed() const { return armed_; }\n\n"
  "    void takeoff_to(double height_m) { arm();  target_m_ = height_m;  mode_ = Mode::TakingOff; }\n"
  "    void land()                      { mode_ = Mode::Landing;  landed_still_s_ = 0; }\n"
  "    void hold_height(double height_m) { target_m_ = height_m;  mode_ = Mode::Hold; }\n"
  "    void fly_by_stick()              { mode_ = Mode::Stick; }\n\n"
  "    Mode   mode() const        { return mode_; }\n"
  "    double height_m() const    { return hgt_.height_m(); }    // what the drone believes, not the truth\n"
  "    double climb_mps() const   { return hgt_.climb_mps(); }\n"
  "    double height_target() const { return target_m_; }\n"
  "    const HeightEstimator& height_estimator() const { return hgt_; }\n\n"
  "    void step(Hal& hal);                                   // run once per IMU sample\n"
  "    const AttitudeEstimator& estimator() const { return est_; }"),
 ("    uint64_t           last_us_ = 0;\n    bool               have_last_ = false, limited_ = false;",
  "    HeightEstimator    hgt_;\n    HeightController   height_;\n    Mode               mode_ = Mode::Stick;\n"
  "    bool               armed_ = true;\n    double             target_m_ = 0, landed_still_s_ = 0;\n"
  "    uint64_t           last_us_ = 0;\n    bool               have_last_ = false, limited_ = false;"),
], done_mark="takeoff_to")

patch("vehicle/quad/flight.cpp", [
 ('#include "flight.h"\n', '#include "flight.h"\n#include <algorithm>\n#include <limits>\n'),
 ("    ImuSample imu = hal.read_imu();\n    est_.update(imu);\n"
  "    MotorCommand m;                                   // all zeros = motors stopped\n"
  "    if (imu.valid) {",
  "    ImuSample imu = hal.read_imu();\n    est_.update(imu);\n"
  "    hgt_.predict(imu, est_.attitude());               // how high are we and how fast are we going up\n"
  "    hgt_.correct(hal.read_baro());\n"
  "    MotorCommand m;                                   // all zeros = motors stopped\n"
  "    if (imu.valid && armed_) {"),
 ("        Vec3 want_rate = target_rate_;                // what turning rate do we want right now?",
  "        // Where does the throttle come from? In Stick mode, from whoever last commanded us. Otherwise the\n"
  "        // height loops work it out, and the tilt correction keeps the UPWARD part of the thrust steady when\n"
  "        // the drone is leaning (lean 30 degrees and only cos(30) of the thrust still points up).\n"
  "        double throttle = throttle_;\n"
  "        if (mode_ != Mode::Stick && hgt_.ready() && dt > 0) {\n"
  "            const double nan = std::numeric_limits<double>::quiet_NaN();\n"
  "            double want_climb = nan;                  // Hold: let the height loop decide\n"
  "            if (mode_ == Mode::TakingOff) {\n"
  "                // Taking off is just holding the target with a speed limit on the way up. Easing off as it\n"
  "                // arrives, instead of climbing flat out until the last moment, is what stops the overshoot.\n"
  "                want_climb = std::clamp(p_.height.height_p * (target_m_ - hgt_.height_m()),\n"
  "                                        -p_.height.climb_down_max, p_.takeoff_climb);\n"
  "                // Arrived. Just change mode: the height loop keeps what it has learned about this drone\n"
  "                // on the way up, which is worth more than starting again from the guessed hover throttle.\n"
  "                if (hgt_.height_m() >= target_m_ - 0.15) mode_ = Mode::Hold;\n"
  "            } else if (mode_ == Mode::Landing) {\n"
  "                want_climb = -p_.land_climb;\n"
  "                // It has landed when it stops going down even though we are still asking it to. Wait a\n"
  "                // moment before believing it, so a gust or a bounce does not look like the ground.\n"
  "                landed_still_s_ = (hgt_.climb_mps() > -0.12) ? landed_still_s_ + dt : 0;\n"
  "                if (landed_still_s_ > 0.7) { mode_ = Mode::Landed;  armed_ = false; }\n"
  "            }\n"
  "            throttle = height_.update(hgt_.height_m(), hgt_.climb_mps(), target_m_, dt, want_climb);\n"
  "            if (est_.ready()) {\n"
  "                const Euler e = to_euler(est_.attitude());\n"
  "                throttle /= std::max(0.5, std::cos(e.roll) * std::cos(e.pitch));\n"
  "            }\n"
  "            throttle = std::min(throttle, 1.0);\n"
  "        }\n\n"
  "        Vec3 want_rate = target_rate_;                // what turning rate do we want right now?"),
 ("MixResult r = mix(p_.mixer, throttle_, d.x, d.y, d.z, p_.motor_min);",
  "MixResult r = mix(p_.mixer, throttle, d.x, d.y, d.z, p_.motor_min);"),
 ("    } else {\n        rate_.reset();", "    } else {\n        rate_.reset();  landed_still_s_ = 0;"),
], done_mark="Mode::TakingOff")

# ---- the viewer: a Flight window with Arm, Take off, Hold and Land ----
patch("viewer/flight_viewer.cpp", [
 ('#include "plots.h"\n', '#include "plots.h"\n#include "flight_panel.h"\n'),
 ("        gui::frame_begin();                             // the new panels go over the old menu\n",
  "        gui::frame_begin();                             // the new panels go over the old menu\n"
  "        gui::flight_panel(*flight, -s.pos.z, (float)w);  // arm, take off, hold, land\n"),
 ("        throttle = fp.hover_throttle + (held(GLFW_KEY_Z) ? 0.04 : 0) - (held(GLFW_KEY_X) ? 0.04 : 0);",
  "        // Z and X still work, but only while nobody has asked the drone to fly itself (piece 38).\n"
  "        if (held(GLFW_KEY_Z) || held(GLFW_KEY_X)) flight->fly_by_stick();\n"
  "        throttle = fp.hover_throttle + (held(GLFW_KEY_Z) ? 0.04 : 0) - (held(GLFW_KEY_X) ? 0.04 : 0);"),
], done_mark="flight_panel.h")
