#!/usr/bin/env python3
# piece 35: work the simulator's numbers out from ONE real flight, instead of from bench tests.
# Safe: changes nothing unless every old text is found exactly once.
import sys, shutil
def patch(path, edits, tag="bak_piece35", done_mark=None):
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

patch("CMakeLists.txt", [
 ("quad_test(test_wind quadsim)", "quad_test(test_wind quadsim)\nquad_test(test_flight_fit quadsim)"),
 ("  add_executable(frame_calc tools/frame_calc.cpp)\n  target_link_libraries(frame_calc quadsim)\nendif()\n",
  "  add_executable(frame_calc tools/frame_calc.cpp)\n  target_link_libraries(frame_calc quadsim)\nendif()\n"
  "# piece 35: fit the numbers to one measured flight\n"
  "if(EXISTS ${CMAKE_SOURCE_DIR}/tools/flight_fit.cpp)\n"
  "  add_executable(flight_fit tools/flight_fit.cpp)\n"
  "  target_link_libraries(flight_fit quadsim)\n"
  "endif()\n"),
], done_mark="flight_fit")
