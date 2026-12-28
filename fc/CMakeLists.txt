cmake_minimum_required(VERSION 3.16)
project(quad_fc CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Werror)
enable_testing()

include_directories(libs sim/quadsim hal vehicle/quad tests)
include_directories(SYSTEM third_party/stb)           # piece M6b: stb_image (public domain); SYSTEM = its own warnings are not ours

# ---- the pretend world (never linked into the flight code) ----
add_library(quadsim sim/quadsim/quadsim.cpp)
add_library(hal_sim hal/hal_sim.cpp)
target_link_libraries(hal_sim PUBLIC quadsim)

# ---- the flight code (must not link or mention the simulator) ----
set(FLIGHT_SRC vehicle/quad/est.cpp vehicle/quad/flight.cpp vehicle/quad/mixer.cpp)
if(EXISTS ${CMAKE_SOURCE_DIR}/vehicle/quad/rate.cpp)        # appears in step 11, piece 4
  list(APPEND FLIGHT_SRC vehicle/quad/rate.cpp)
endif()
foreach(f attitude attitude_ctrl)                           # appear in step 12, pieces 1 and 2
  if(EXISTS ${CMAKE_SOURCE_DIR}/vehicle/quad/${f}.cpp)
    list(APPEND FLIGHT_SRC vehicle/quad/${f}.cpp)
  endif()
endforeach()
# Piece 45: these sources are what goes on the board. They are compiled without exceptions and without run-time type
# information, so nothing in them can throw, and a throw added later stops the build. (mixer_build.cpp is the one
# setup helper that may refuse a bad table; the board gets the finished table as constants.)
set_source_files_properties(${FLIGHT_SRC} PROPERTIES COMPILE_OPTIONS "-fno-exceptions;-fno-rtti")
list(APPEND FLIGHT_SRC vehicle/quad/mixer_build.cpp)
add_library(flight ${FLIGHT_SRC})

# ---- tests: one helper so every test is declared the same way ----
# CFG_PATH points at config/vehicle.cfg (typed by hand) in this folder, so ctest works from any directory.
function(quad_test name)
  add_executable(${name} tests/${name}.cpp)
  target_link_libraries(${name} ${ARGN})
  target_compile_definitions(${name} PRIVATE CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\"
                                                 SIM_CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
  add_test(NAME ${name} COMMAND ${name})
endfunction()

quad_test(test_math)
quad_test(test_quadsim_openloop quadsim)
quad_test(test_drag quadsim)
quad_test(test_ground quadsim)
quad_test(test_world quadsim)
quad_test(test_props quadsim)
quad_test(test_world_edit quadsim)
quad_test(test_scenery quadsim)                 # piece L2: OpenStreetMap scenery
quad_test(test_arm_lab)                          # piece L3: arm formulas
quad_test(test_vibration hal_sim flight)        # piece L3b: motor shaking
quad_test(test_play quadsim)                     # pieces L4 to L7
quad_test(test_battery_idle quadsim)
quad_test(test_flight_log)
target_include_directories(test_flight_log PRIVATE viewer)
quad_test(test_profiles)
target_include_directories(test_profiles PRIVATE viewer)
quad_test(test_fuzzy)
target_include_directories(test_fuzzy PRIVATE viewer)
quad_test(test_beep)
target_include_directories(test_beep PRIVATE viewer)
quad_test(test_prop quadsim)
quad_test(test_battery quadsim)
quad_test(test_wind quadsim)
quad_test(test_flight_fit quadsim)
quad_test(test_near_ground quadsim)
quad_test(test_height_est hal_sim flight)
quad_test(test_takeoff hal_sim flight)
quad_test(test_poshold hal_sim flight)
quad_test(test_mission hal_sim flight)
quad_test(test_plan)    # piece M3: waypoint plan logic of the ground station (header only)
quad_test(test_plan_world)    # piece M6a: warnings from the simulated world (buildings, trees, no-fly circles)
quad_test(test_tiles)    # piece M6b: map tile maths and the picture reader
quad_test(test_terrain)    # piece M6c: ground height grid and the plan warnings from it
quad_test(test_airspace)    # piece M6d: airports, their distance bands and the plan warnings
quad_test(test_prearm hal_sim flight)
quad_test(test_failsafe hal_sim flight)
quad_test(test_noalloc hal_sim flight)
# Piece 46: the firmware's flight loop (firmware/app.cpp) checked on the computer. The rest of firmware/ is built by its own Makefile.
add_executable(test_fw_app tests/test_fw_app.cpp firmware/app.cpp)
target_include_directories(test_fw_app PRIVATE firmware)
target_link_libraries(test_fw_app flight)
add_test(NAME test_fw_app COMMAND test_fw_app)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
if(EXISTS ${CMAKE_SOURCE_DIR}/third_party/mavlink/common/mavlink.h)
  add_library(mavlink_link STATIC link/mav_vehicle.cpp link/mav_gcs.cpp)
  target_include_directories(mavlink_link PUBLIC link)
  target_include_directories(mavlink_link SYSTEM PUBLIC third_party/mavlink/common)   # not our code: its warnings stay quiet
  target_link_libraries(mavlink_link PUBLIC flight)
  quad_test(test_mavlink hal_sim flight mavlink_link)
  quad_test(test_param_info flight mavlink_link)   # piece M5: parameter descriptions, search and .param files
  quad_test(test_mav_inspect mavlink_link)         # piece M6: the message inspector
quad_test(test_preflight)                        # piece M7: the before-you-fly checklist and the failsafe words
quad_test(test_tlog)                             # piece M8: flight logs
quad_test(test_sensor_view mavlink_link)          # piece M7b: live sensor readings
quad_test(test_sensor_multi mavlink_link)         # piece M7c: three IMUs, agreement, graph traces
  quad_test(test_serial hal_sim flight mavlink_link)
  quad_test(test_tcp mavlink_link)
  add_executable(sitl tools/sitl.cpp)
  target_link_libraries(sitl hal_sim flight mavlink_link)
  target_include_directories(sitl PRIVATE link)
  target_compile_definitions(sitl PRIVATE CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\"
                                          SIM_CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\"
                                          FLIGHT_PARAMS_PATH=\"${CMAKE_SOURCE_DIR}/config/flight_params.cfg\")
endif()
quad_test(test_frame quadsim)
quad_test(test_vehicle_knobs hal_sim flight)
quad_test(test_drones hal_sim flight)
quad_test(test_parts_db)
target_compile_definitions(test_parts_db PRIVATE PARTS_DIR=\"${CMAKE_SOURCE_DIR}/config/parts\")
quad_test(test_sensors_db)
target_compile_definitions(test_sensors_db PRIVATE PARTS_DIR=\"${CMAKE_SOURCE_DIR}/config/parts\")
quad_test(test_build_calc)
target_compile_definitions(test_build_calc PRIVATE PARTS_DIR=\"${CMAKE_SOURCE_DIR}/config/parts\")
quad_test(test_build_apply hal_sim flight)
target_compile_definitions(test_build_apply PRIVATE PARTS_DIR=\"${CMAKE_SOURCE_DIR}/config/parts\")
quad_test(test_payload)
target_compile_definitions(test_payload PRIVATE PARTS_DIR=\"${CMAKE_SOURCE_DIR}/config/parts\")
quad_test(test_prop_catalogue)
target_compile_definitions(test_prop_catalogue PRIVATE PARTS_DIR=\"${CMAKE_SOURCE_DIR}/config/parts\")
quad_test(test_heavy_parts)
target_compile_definitions(test_heavy_parts PRIVATE PARTS_DIR=\"${CMAKE_SOURCE_DIR}/config/parts\")
quad_test(test_build_warn)
target_compile_definitions(test_build_warn PRIVATE PARTS_DIR=\"${CMAKE_SOURCE_DIR}/config/parts\")
quad_test(test_materials_more)
target_compile_definitions(test_materials_more PRIVATE PARTS_DIR=\"${CMAKE_SOURCE_DIR}/config/parts\")
quad_test(test_plugin flight ${CMAKE_DL_LIBS})                  # typed code: needs g++ on the PC while the test runs
target_compile_definitions(test_plugin PRIVATE REPO_DIR=\"${CMAKE_SOURCE_DIR}\")
quad_test(test_user_hooks hal_sim flight ${CMAKE_DL_LIBS})
target_compile_definitions(test_user_hooks PRIVATE REPO_DIR=\"${CMAKE_SOURCE_DIR}\")
quad_test(test_guard hal_sim flight ${CMAKE_DL_LIBS})
target_compile_definitions(test_guard PRIVATE REPO_DIR=\"${CMAKE_SOURCE_DIR}\")
quad_test(test_user_code hal_sim flight ${CMAKE_DL_LIBS})
target_compile_definitions(test_user_code PRIVATE REPO_DIR=\"${CMAKE_SOURCE_DIR}\")
quad_test(test_score hal_sim flight ${CMAKE_DL_LIBS})
target_compile_definitions(test_score PRIVATE REPO_DIR=\"${CMAKE_SOURCE_DIR}\")
quad_test(test_att_filter hal_sim flight ${CMAKE_DL_LIBS})
target_compile_definitions(test_att_filter PRIVATE REPO_DIR=\"${CMAKE_SOURCE_DIR}\")
quad_test(test_pid_step hal_sim flight)
quad_test(test_lockstep         hal_sim flight)
quad_test(test_sensors          hal_sim)
quad_test(test_estimator        hal_sim flight)
# These two are added by step 11; they are picked up automatically once the files exist.
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_mixer.cpp)
  quad_test(test_mixer          flight quadsim)
endif()
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_control.cpp)
  quad_test(test_control        hal_sim flight)
endif()

# The rule from build.sh, as a test: nothing under vehicle/ may mention the simulator.
add_test(NAME rule_flight_code_clean
         COMMAND sh -c "! grep -rnE 'quadsim|hal_sim|QuadSim|sim_sensors' ${CMAKE_SOURCE_DIR}/vehicle")
# Piece 45: and nothing in it that a microcontroller cannot have (memory requests, exceptions, files, printing).
add_test(NAME rule_flight_code_embedded
         COMMAND sh ${CMAKE_SOURCE_DIR}/tools/check_embedded.sh ${CMAKE_SOURCE_DIR})

# ---- small programs to look at numbers ----
add_executable(demo_sensors   tools/demo_sensors.cpp)
target_link_libraries(demo_sensors hal_sim)
add_executable(demo_estimator tools/demo_estimator.cpp)
target_link_libraries(demo_estimator hal_sim flight)
if(EXISTS ${CMAKE_SOURCE_DIR}/tools/try_mix.cpp)
  add_executable(try_mix tools/try_mix.cpp)
  target_link_libraries(try_mix flight)
endif()

# step 11, piece 4: the rate controller's own test
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_rate.cpp)
  quad_test(test_rate flight)
endif()

# step 12, piece 1: the attitude error
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_attitude.cpp)
  quad_test(test_attitude flight)
endif()

# step 12, piece 2: the attitude loop
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_attitude_ctrl.cpp)
  quad_test(test_attitude_ctrl flight)
endif()

# step 12, piece 3: watch the attitude loop
if(EXISTS ${CMAKE_SOURCE_DIR}/tools/demo_attitude.cpp)
  add_executable(demo_attitude tools/demo_attitude.cpp)
  target_link_libraries(demo_attitude hal_sim flight)
  target_compile_definitions(demo_attitude PRIVATE CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\")
endif()

# step 12, piece 4: the attitude loop in the simulator
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_flight_attitude.cpp)
  quad_test(test_flight_attitude hal_sim flight)
endif()

# step 12, piece 5: the viewer flown by the real flight code (needs GLFW and OpenGL; skipped if they are missing)
find_library(GLFW_LIB glfw)
find_package(OpenGL)
# piece 30a: Dear ImGui, copied into third_party/imgui (MIT licence). Warnings off: it is not our code.
if(GLFW_LIB AND OpenGL_FOUND AND EXISTS ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui.cpp)
  add_library(imgui_lib STATIC third_party/imgui/imgui.cpp third_party/imgui/imgui_draw.cpp
              third_party/imgui/imgui_tables.cpp third_party/imgui/imgui_widgets.cpp
              third_party/imgui/backends/imgui_impl_glfw.cpp third_party/imgui/backends/imgui_impl_opengl2.cpp)
  if(EXISTS ${CMAKE_SOURCE_DIR}/third_party/implot/implot.cpp)      # piece 37: the plotting add-on (MIT too)
    target_sources(imgui_lib PRIVATE third_party/implot/implot.cpp third_party/implot/implot_items.cpp)
  endif()
  target_include_directories(imgui_lib PUBLIC third_party/imgui third_party/imgui/backends third_party/implot)
  target_compile_options(imgui_lib PRIVATE -w)
  target_link_libraries(imgui_lib PUBLIC ${GLFW_LIB} OpenGL::GL)
endif()
if(GLFW_LIB AND OpenGL_FOUND AND EXISTS ${CMAKE_SOURCE_DIR}/viewer/flight_viewer.cpp)
  add_executable(flight_viewer viewer/flight_viewer.cpp)
  target_include_directories(flight_viewer PRIVATE viewer)
  target_link_libraries(flight_viewer hal_sim flight ${GLFW_LIB} OpenGL::GL imgui_lib ${CMAKE_DL_LIBS})
  target_compile_definitions(flight_viewer PRIVATE REPO_DIR=\"${CMAKE_SOURCE_DIR}\")
  target_compile_definitions(flight_viewer PRIVATE FONT_PATH=\"${CMAKE_SOURCE_DIR}/assets/fonts/Roboto-Medium.ttf\")
  target_compile_definitions(flight_viewer PRIVATE CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\"
                                                  SIM_CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
  target_include_directories(flight_viewer PRIVATE ${CMAKE_SOURCE_DIR}/third_party/cgltf)
  target_compile_definitions(flight_viewer PRIVATE GL_GLEXT_PROTOTYPES=1 ASSET_DIR=\"${CMAKE_SOURCE_DIR}/assets/models\")
endif()

# config step, piece 2: motor numbers in datasheet units (rpm, newtons) read from config/vehicle.cfg
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_motor_cfg.cpp AND EXISTS ${CMAKE_SOURCE_DIR}/config/vehicle.cfg)
  quad_test(test_motor_cfg quadsim)
  target_compile_definitions(test_motor_cfg PRIVATE VEHICLE_CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\"
                                                    DERIVED_CFG_PATH=\"${CMAKE_SOURCE_DIR}/derived.cfg\")
endif()

# config step, piece 3: the whole simulated vehicle (mass, inertia, motors) from config/vehicle.cfg
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_vehicle_cfg.cpp AND EXISTS ${CMAKE_SOURCE_DIR}/config/vehicle.cfg)
  quad_test(test_vehicle_cfg quadsim)
  target_compile_definitions(test_vehicle_cfg PRIVATE VEHICLE_CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\"
                                                      DERIVED_CFG_PATH=\"${CMAKE_SOURCE_DIR}/derived.cfg\")
endif()

# config step, piece 5: how the simulated IMU misbehaves, from config/sim_sensors.cfg (simulator only)
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_sim_sensors_cfg.cpp AND EXISTS ${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg)
  quad_test(test_sim_sensors_cfg quadsim)
  target_compile_definitions(test_sim_sensors_cfg PRIVATE SIM_SENSORS_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
endif()

# config step, piece 6: how the IMU chip is turned on the frame, and calibration offsets
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_imu_mount.cpp)
  quad_test(test_imu_mount hal_sim flight)
endif()

# config step, piece 7: loop rate (vehicle.cfg) and simulator step (sim_sensors.cfg) from the files
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_run_setup.cpp)
  quad_test(test_run_setup hal_sim flight)
  target_compile_definitions(test_run_setup PRIVATE SIM_SENSORS_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
endif()

# config step, piece 8: air pressure and height (the barometer maths)
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_atmosphere.cpp)
  quad_test(test_atmosphere)
endif()

# config step, piece 9: the simulated barometer (rate from vehicle.cfg; noise, drift, delay, ground pressure from sim_sensors.cfg)
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_baro_model.cpp)
  quad_test(test_baro_model quadsim)
  target_compile_definitions(test_baro_model PRIVATE SIM_SENSORS_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
endif()

# config step, piece 10: the barometer through the HAL, and BaroHeight on the flight side
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_baro_hal.cpp)
  quad_test(test_baro_hal hal_sim flight)
  target_compile_definitions(test_baro_hal PRIVATE SIM_SENSORS_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
endif()

# config step, piece 11: the simulated compass
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_mag_model.cpp)
  quad_test(test_mag_model quadsim)
  target_compile_definitions(test_mag_model PRIVATE SIM_SENSORS_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
endif()

# config step, piece 12: the compass through the HAL, and MagHeading on the flight side
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_mag_hal.cpp)
  quad_test(test_mag_hal hal_sim flight)
  target_compile_definitions(test_mag_hal PRIVATE SIM_SENSORS_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
endif()

# config step, piece 13: sanity checks on vehicle.cfg, and a tool that prints them
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_vehicle_check.cpp)
  quad_test(test_vehicle_check)
  add_executable(check_config tools/check_config.cpp)
endif()

# config step, piece 14: the generator. vehicle.cfg -> build/gen/vehicle_gen.h (rebuilt by itself whenever vehicle.cfg changes)
if(EXISTS ${CMAKE_SOURCE_DIR}/tools/frame_calc.cpp)
  add_executable(frame_calc tools/frame_calc.cpp)
  target_link_libraries(frame_calc quadsim)
endif()
# piece 35: fit the numbers to one measured flight
if(EXISTS ${CMAKE_SOURCE_DIR}/tools/flight_fit.cpp)
  add_executable(flight_fit tools/flight_fit.cpp)
  target_link_libraries(flight_fit quadsim)
endif()
if(EXISTS ${CMAKE_SOURCE_DIR}/tools/gen_vehicle.cpp)
  add_executable(gen_vehicle tools/gen_vehicle.cpp)
  set(VEHICLE_GEN ${CMAKE_BINARY_DIR}/gen/vehicle_gen.h)
  add_custom_command(OUTPUT ${VEHICLE_GEN}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/gen
    COMMAND gen_vehicle ${CMAKE_SOURCE_DIR}/config/vehicle.cfg ${VEHICLE_GEN}
    DEPENDS gen_vehicle ${CMAKE_SOURCE_DIR}/config/vehicle.cfg
    COMMENT "generating vehicle_gen.h from config/vehicle.cfg")
  add_custom_target(vehicle_gen_header DEPENDS ${VEHICLE_GEN})
  quad_test(test_vehicle_gen)
  add_dependencies(test_vehicle_gen vehicle_gen_header)
  target_include_directories(test_vehicle_gen PRIVATE ${CMAKE_BINARY_DIR}/gen)
  target_compile_definitions(test_vehicle_gen PRIVATE GEN_TOOL=\"$<TARGET_FILE:gen_vehicle>\" GEN_HEADER=\"${VEHICLE_GEN}\")
endif()

# config step, piece 15: the simulated GPS and the earth-to-metres maths
if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_gps_model.cpp)
  quad_test(test_gps_model quadsim)
  target_compile_definitions(test_gps_model PRIVATE SIM_SENSORS_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
endif()

# config step, piece 16: the parts library (config/parts/...) and the tool that copies a part into your files
if(EXISTS ${CMAKE_SOURCE_DIR}/tools/use_part.cpp)
  add_executable(use_part tools/use_part.cpp)
  if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_use_part.cpp)
    quad_test(test_use_part quadsim)
    add_dependencies(test_use_part use_part)
    target_compile_definitions(test_use_part PRIVATE USE_PART_TOOL=\"$<TARGET_FILE:use_part>\" PARTS_DIR=\"${CMAKE_SOURCE_DIR}/config/parts\"
                               SIM_SENSORS_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
  endif()
endif()

# config step, piece 17: show what the barometer numbers do
if(EXISTS ${CMAKE_SOURCE_DIR}/tools/show_baro.cpp)
  add_executable(show_baro tools/show_baro.cpp)
  if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_show_baro.cpp)
    quad_test(test_show_baro)
    add_dependencies(test_show_baro show_baro)
    target_compile_definitions(test_show_baro PRIVATE SHOW_BARO_TOOL=\"$<TARGET_FILE:show_baro>\" SIM_SENSORS_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
  endif()
endif()


# config step, piece 18: a window that shows the barometer numbers live (needs GLFW and OpenGL; skipped if they are missing)
if(GLFW_LIB AND OpenGL_FOUND AND EXISTS ${CMAKE_SOURCE_DIR}/tools/baro_viewer.cpp)
  add_executable(baro_viewer tools/baro_viewer.cpp)
  target_link_libraries(baro_viewer ${GLFW_LIB} OpenGL::GL)
endif()

# config step, piece 20: show what the compass numbers do
if(EXISTS ${CMAKE_SOURCE_DIR}/tools/show_mag.cpp)
  add_executable(show_mag tools/show_mag.cpp)
  if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_show_mag.cpp)
    quad_test(test_show_mag)
    add_dependencies(test_show_mag show_mag)
    target_compile_definitions(test_show_mag PRIVATE SHOW_MAG_TOOL=\"$<TARGET_FILE:show_mag>\" SIM_SENSORS_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
  endif()
endif()

# config step, piece 23: show what the IMU numbers do
if(EXISTS ${CMAKE_SOURCE_DIR}/tools/show_imu.cpp)
  add_executable(show_imu tools/show_imu.cpp)
  if(EXISTS ${CMAKE_SOURCE_DIR}/tests/test_show_imu.cpp)
    quad_test(test_show_imu)
    add_dependencies(test_show_imu show_imu)
    target_compile_definitions(test_show_imu PRIVATE SHOW_IMU_TOOL=\"$<TARGET_FILE:show_imu>\" SIM_SENSORS_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
  endif()
endif()

# config step, piece 25: pictures of the drone in every look (needs GLFW and OpenGL; skipped if they are missing)
if(GLFW_LIB AND OpenGL_FOUND AND EXISTS ${CMAKE_SOURCE_DIR}/tools/drone_photo.cpp)
  add_executable(drone_photo tools/drone_photo.cpp)
  target_include_directories(drone_photo PRIVATE viewer)
  target_link_libraries(drone_photo hal_sim ${GLFW_LIB} OpenGL::GL)
  target_include_directories(drone_photo PRIVATE ${CMAKE_SOURCE_DIR}/third_party/cgltf)
  target_compile_definitions(drone_photo PRIVATE GL_GLEXT_PROTOTYPES=1 ASSET_DIR=\"${CMAKE_SOURCE_DIR}/assets/models\")
endif()

# piece 39: the ground station window (gcs), and the viewer's MAVLink link (both need the MAVLink headers; gcs also needs ImGui)
if(TARGET mavlink_link AND TARGET imgui_lib AND EXISTS ${CMAKE_SOURCE_DIR}/gcs/gcs.cpp)
  add_executable(gcs gcs/gcs.cpp)
  target_include_directories(gcs PRIVATE viewer)
  target_link_libraries(gcs mavlink_link imgui_lib)
  target_compile_definitions(gcs PRIVATE FONT_PATH=\"${CMAKE_SOURCE_DIR}/assets/fonts/Roboto-Medium.ttf\")
endif()
if(TARGET mavlink_link AND TARGET flight_viewer)
  target_link_libraries(flight_viewer mavlink_link)
  target_compile_definitions(flight_viewer PRIVATE HAVE_MAVLINK=1 FLIGHT_PARAMS_PATH=\"${CMAKE_SOURCE_DIR}/config/flight_params.cfg\")
endif()

# ---- HITL: the board in the loop ----
quad_test(test_hitl flight mavlink_link)
target_include_directories(test_hitl PRIVATE firmware)
add_executable(hitl_fake_board tools/hitl_fake_board.cpp)
target_include_directories(hitl_fake_board PRIVATE firmware)
target_link_libraries(hitl_fake_board mavlink_link)
add_executable(hitl_fly tools/hitl_fly.cpp)
target_include_directories(hitl_fly PRIVATE link)
target_link_libraries(hitl_fly hal_sim flight)
target_compile_definitions(hitl_fly PRIVATE CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\" SIM_CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\")
if(TARGET flight_viewer)
  target_include_directories(flight_viewer PRIVATE link)
endif()

quad_test(test_patterns)    # flight patterns and the simulation clock

quad_test(test_batch2 hal_sim flight mavlink_link)   # mission actions, rally points, no-go shapes

quad_test(test_batch3 hal_sim flight mavlink_link)   # KML, log compare, call-outs, calibration, the board as autopilot
target_include_directories(test_batch3 PRIVATE firmware)

# ---- UI tests: the viewer is driven by a script of clicks and keys (viewer/script.h) and its state is checked (tests/ui/*.txt).
# They need a display; without one they report SKIPPED (exit code 77). Under xvfb-run they run on a machine with no screen.
if(TARGET flight_viewer)
  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_FOUND)
    foreach(scn palette pid failsafe)
      add_test(NAME ui_${scn} COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/run_ui_test.py $<TARGET_FILE:flight_viewer> ${CMAKE_SOURCE_DIR}/tests/ui/${scn}.txt)
      set_tests_properties(ui_${scn} PROPERTIES SKIP_RETURN_CODE 77 RUN_SERIAL TRUE TIMEOUT 300)
    endforeach()
  endif()
endif()
