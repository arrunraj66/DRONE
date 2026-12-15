#!/usr/bin/env python3
# piece 46: the firmware folder (startup, linker script, flight loop for the STM32H7). This script only adds the computer-side test of the flight loop to CMake.
# Safe: a file is changed only if every old text is found exactly once; a file that already has the change is skipped.
# Backups are kept next to each file as <name>.bak_piece46.
import sys, shutil
def patch(path, edits, done_mark=None, done_absent=None):
    s = open(path).read()
    if (done_mark is not None and done_mark in s) or (done_absent is not None and done_absent not in s):
        print(path, ": already applied, skipped"); return
    for old, new in edits:
        n = s.count(old)
        if n != 1:
            print(path, ": expected 1 match, found", n, "for:", old[:70].replace("\n", " ")); sys.exit(1)
    for old, new in edits: s = s.replace(old, new)
    shutil.copy(path, path + ".bak_piece46")
    open(path, "w").write(s)
    print(path, ": patched (", len(edits), "changes, backup", path + ".bak_piece46)")

patch('CMakeLists.txt', [
 (r'''quad_test(test_noalloc hal_sim flight)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
''',
  r'''quad_test(test_noalloc hal_sim flight)
# Piece 46: the firmware's flight loop (firmware/app.cpp) checked on the computer. The rest of firmware/ is built by its own Makefile.
add_executable(test_fw_app tests/test_fw_app.cpp firmware/app.cpp)
target_include_directories(test_fw_app PRIVATE firmware)
target_link_libraries(test_fw_app flight)
add_test(NAME test_fw_app COMMAND test_fw_app)
# piece 39: MAVLink. The headers come from tools/get_mavlink.sh; without them none of this is built.
'''),
], done_mark="# Piece 46: the firmware's flight loop (firmware/app.cpp) checked on the computer. The rest of firmware/ is built by its own Makefile.")
