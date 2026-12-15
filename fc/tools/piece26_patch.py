#!/usr/bin/env python3
"""piece 26: switch on the real-mesh look. Run in ~/drone_cube/fc AFTER unzipping piece26.zip there.
Changes viewer/flight_viewer.cpp (2 edits) and CMakeLists.txt (2 edits). Checks first; touches nothing unless every old text is found exactly once.
Saves backups as <file>.bak_piece26. Running it twice says 'already applied'."""
import sys, shutil, os
def patch(path, edits, label):
    if not os.path.exists(path): print(f"SKIP    {path} not found ({label})"); return 0
    s = open(path).read()
    if all(new in s for _, new in edits): print(f"already applied: {path}"); return 0
    for old, new in edits:
        if s.count(old) != 1: print(f"STOP    {path}: expected exactly one of:\n   {old!r}\n   found {s.count(old)}. Nothing changed."); return 1
    shutil.copy(path, path + ".bak_piece26")
    for old, new in edits: s = s.replace(old, new)
    open(path, "w").write(s); print(f"{len(edits)} edits applied: {path}"); return 0
rc = patch("viewer/flight_viewer.cpp", [
    ('#include "drone_model.h"', '#include "drone_draw.h"'),
    ("dm::draw_model((int)look_model,", "dd::draw_any((int)look_model,"),
], "viewer")
fv = '''  target_compile_definitions(flight_viewer PRIVATE CFG_PATH=\\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\\"
                                                  SIM_CFG_PATH=\\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\\")'''
rc |= patch("CMakeLists.txt", [
    (fv, fv + '''
  target_include_directories(flight_viewer PRIVATE ${CMAKE_SOURCE_DIR}/third_party/cgltf)
  target_compile_definitions(flight_viewer PRIVATE GL_GLEXT_PROTOTYPES=1 ASSET_DIR=\\"${CMAKE_SOURCE_DIR}/assets/models\\")'''),
    ("  target_link_libraries(drone_photo hal_sim ${GLFW_LIB} OpenGL::GL)\n",
     "  target_link_libraries(drone_photo hal_sim ${GLFW_LIB} OpenGL::GL)\n  target_include_directories(drone_photo PRIVATE ${CMAKE_SOURCE_DIR}/third_party/cgltf)\n  target_compile_definitions(drone_photo PRIVATE GL_GLEXT_PROTOTYPES=1 ASSET_DIR=\\\"${CMAKE_SOURCE_DIR}/assets/models\\\")\n"),
], "cmake")
sys.exit(rc)
