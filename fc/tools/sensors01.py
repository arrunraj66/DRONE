#!/usr/bin/env python3
# sensors01.py: piece 59b, adds the sensor-catalogue test to CMakeLists.txt (two lines). Run from ~/drone_cube/fc:  python3 tools/sensors01.py
# Checked first, a copy is kept as CMakeLists.txt.bak_sensors01, safe to run twice. Needs piece 59a (parts01.py) done first.
import os, shutil, sys
path = "CMakeLists.txt"
if not os.path.exists(path):
    print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ?)");  sys.exit(1)
text = open(path).read()
anchor = ("quad_test(test_parts_db)\n"
          "target_compile_definitions(test_parts_db PRIVATE PARTS_DIR=\\\"${CMAKE_SOURCE_DIR}/config/parts\\\")\n")
add = ("quad_test(test_sensors_db)\n"
       "target_compile_definitions(test_sensors_db PRIVATE PARTS_DIR=\\\"${CMAKE_SOURCE_DIR}/config/parts\\\")\n")
if "test_sensors_db" in text:
    print(f"{path} : already done")
elif text.count(anchor) != 1:
    print(f"{path} : NOT changed (the test_parts_db lines were found {text.count(anchor)} times, need 1; run parts01.py first)");  sys.exit(1)
else:
    shutil.copy(path, path + ".bak_sensors01")
    open(path, "w").write(text.replace(anchor, anchor + add))
    print(f"{path} : patched (2 lines)")
print("sensors01: done")
