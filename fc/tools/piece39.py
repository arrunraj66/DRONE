#!/usr/bin/env python3
# piece 39: the drone speaks MAVLink. Live tuning in the flight code, the link library, the headless simulator (sitl),
# the ground station (gcs) and a MAVLink link in the viewer. Safe: changes nothing unless every old text is found exactly once.
import os, sys, shutil
def patch(path, edits, tag="bak_piece39", done_mark=None):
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

# ---- the controllers can be re-tuned while flying (a ground station changes numbers; the I part is kept) ----
patch("vehicle/quad/rate.h", [
 ("    void reset() { integ_ = Vec3{}; }\n",
  "    void reset() { integ_ = Vec3{}; }\n    void set_params(const RateParams& p) { p_ = p; }      // live tuning: the I part is kept\n")],
 done_mark="set_params")
patch("vehicle/quad/attitude_ctrl.h", [
 ("    Vec3 update(Quat q_est, Quat q_target) const;\nprivate:",
  "    Vec3 update(Quat q_est, Quat q_target) const;\n    void set_params(const AttitudeParams& p) { p_ = p; }  // live tuning\nprivate:")],
 done_mark="set_params")
patch("vehicle/quad/height_ctrl.h", [
 ("    void reset(double hover_throttle) { integ_ = 0;  hover_ = hover_throttle; }\n",
  "    void reset(double hover_throttle) { integ_ = 0;  hover_ = hover_throttle; }\n"
  "    void set_params(const HeightParams& p) { p_ = p; }    // live tuning: the I part and the hover throttle are kept\n")],
 done_mark="set_params")
patch("vehicle/quad/flight.h", [
 ("    bool motors_limited() const { return limited_; }       // true if the last push was too big and was cut back\n",
  "    bool motors_limited() const { return limited_; }       // true if the last push was too big and was cut back\n"
  "    // Live tuning, used by the ground station. Gains take effect at once. A new hover_throttle is used from the next arm.\n"
  "    const Params& params() const { return p_; }\n"
  "    void set_params(const Params& p) { p_ = p;  rate_.set_params(p.rate);  att_.set_params(p.att);  height_.set_params(p.height); }\n")],
 done_mark="set_params")

# ---- the build: the link library, its test, the headless simulator, the ground station, the viewer's link ----
patch("CMakeLists.txt", [
 ("quad_test(test_takeoff hal_sim flight)",
  "quad_test(test_takeoff hal_sim flight)\n"
  "# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.\n"
  "if(EXISTS ${CMAKE_SOURCE_DIR}/third_party/mavlink/common/mavlink.h)\n"
  "  add_library(mavlink_link STATIC link/mav_vehicle.cpp link/mav_gcs.cpp)\n"
  "  target_include_directories(mavlink_link PUBLIC link)\n"
  "  target_include_directories(mavlink_link SYSTEM PUBLIC third_party/mavlink/common)   # not our code: its warnings stay quiet\n"
  "  target_link_libraries(mavlink_link PUBLIC flight)\n"
  "  quad_test(test_mavlink hal_sim flight mavlink_link)\n"
  "  add_executable(sitl tools/sitl.cpp)\n"
  "  target_link_libraries(sitl hal_sim flight mavlink_link)\n"
  "  target_compile_definitions(sitl PRIVATE CFG_PATH=\\\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\\\"\n"
  "                                          SIM_CFG_PATH=\\\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\\\"\n"
  "                                          FLIGHT_PARAMS_PATH=\\\"${CMAKE_SOURCE_DIR}/config/flight_params.cfg\\\")\n"
  "endif()")],
 done_mark="mavlink_link STATIC")
s = open("CMakeLists.txt").read()
if "add_executable(gcs" not in s:
    shutil.copy("CMakeLists.txt", "CMakeLists.txt.bak_piece39b")
    open("CMakeLists.txt", "a").write('''
# piece 39: the ground station window (gcs), and the viewer's MAVLink link (both need the MAVLink headers; gcs also needs ImGui)
if(TARGET mavlink_link AND TARGET imgui_lib AND EXISTS ${CMAKE_SOURCE_DIR}/gcs/gcs.cpp)
  add_executable(gcs gcs/gcs.cpp)
  target_include_directories(gcs PRIVATE viewer)
  target_link_libraries(gcs mavlink_link imgui_lib)
  target_compile_definitions(gcs PRIVATE FONT_PATH=\\"${CMAKE_SOURCE_DIR}/assets/fonts/Roboto-Medium.ttf\\")
endif()
if(TARGET mavlink_link AND TARGET flight_viewer)
  target_link_libraries(flight_viewer mavlink_link)
  target_compile_definitions(flight_viewer PRIVATE HAVE_MAVLINK=1 FLIGHT_PARAMS_PATH=\\"${CMAKE_SOURCE_DIR}/config/flight_params.cfg\\")
endif()
''')
    print("CMakeLists.txt : gcs and viewer link added (backup CMakeLists.txt.bak_piece39b)")

# ---- the viewer: the drone you watch can also be commanded from the ground station ----
patch("viewer/flight_viewer.cpp", [
 ('#include "flight_panel.h"\n',
  '#include "flight_panel.h"\n#ifdef HAVE_MAVLINK\n#include "mav_vehicle.h"\n#include "param_table.h"\n#include "sim_extras.h"\n#include "udp_transport.h"\n#endif\n'),
 ("    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;    // gyro-only estimator for now (see the notes: the normal one is fooled in tilted flight)\n",
  "    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;    // gyro-only estimator for now (see the notes: the normal one is fooled in tilted flight)\n"
  "#ifdef HAVE_MAVLINK\n    params_load(fp, FLIGHT_PARAMS_PATH);            // numbers saved from the ground station\n#endif\n"),
 ("    bool was_touching = false;\n    auto restart = [&]() {",
  "    bool was_touching = false;\n"
  "#ifdef HAVE_MAVLINK\n"
  "    UdpTransport mav_wire(14540, \"127.0.0.1\", 14550);       // the ground station listens on 14550\n"
  "    MavVehicle mav(mav_wire, 1, FLIGHT_PARAMS_PATH);\n"
  "    geo::Origin mav_home;  mav_home.lat_deg = sim_cfg.num(\"gps.origin_lat_deg\");  mav_home.lon_deg = sim_cfg.num(\"gps.origin_lon_deg\");\n"
  "    mav_home.alt_m = sim_cfg.num(\"gps.origin_alt_m\");\n"
  "#endif\n"
  "    auto restart = [&]() {"),
 ("            flight->step(*hal);                     // the flight code reads it and writes the motors\n",
  "            flight->step(*hal);                     // the flight code reads it and writes the motors\n"
  "#ifdef HAVE_MAVLINK\n            mav.service(*flight, *hal, extras_from_sim(*hal, mav_home, qp));   // telemetry out, commands in\n#endif\n")],
 done_mark="HAVE_MAVLINK")
