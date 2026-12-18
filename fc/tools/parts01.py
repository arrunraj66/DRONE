#!/usr/bin/env python3
# parts01.py: piece 59, adds the parts-catalogue test to CMakeLists.txt (two lines). Run from ~/drone_cube/fc:  python3 tools/parts01.py
# Checked first, a copy is kept as CMakeLists.txt.bak_parts01, safe to run twice.
import os, shutil, sys
path = "CMakeLists.txt"
if not os.path.exists(path):
    print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ?)");  sys.exit(1)
text = open(path).read()
anchor = "quad_test(test_drones hal_sim flight)\n"
add = ("quad_test(test_parts_db)\n"
       "target_compile_definitions(test_parts_db PRIVATE PARTS_DIR=\\\"${CMAKE_SOURCE_DIR}/config/parts\\\")\n")
if "test_parts_db" in text:
    print(f"{path} : already done")
elif text.count(anchor) != 1:
    print(f"{path} : NOT changed (the line  {anchor.strip()}  was found {text.count(anchor)} times, need 1)");  sys.exit(1)
else:
    shutil.copy(path, path + ".bak_parts01")
    open(path, "w").write(text.replace(anchor, anchor + add))
    print(f"{path} : patched (2 lines)")
print("parts01: done")
