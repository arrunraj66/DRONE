#!/usr/bin/env python3
# payload01.py: piece 61a, adds the test_payload test to CMakeLists.txt. Run from ~/drone_cube/fc:  python3 tools/payload01.py
# Check-first and safe to run twice. A copy is kept as CMakeLists.txt.bak_payload01.
import os, shutil, sys
path = "CMakeLists.txt"
if not os.path.exists(path):
    print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ?)");  sys.exit(1)
text = open(path).read()
if "test_payload" in text:
    print("test_payload already in CMakeLists.txt");  sys.exit(0)
old = 'quad_test(test_build_apply hal_sim flight)\ntarget_compile_definitions(test_build_apply PRIVATE PARTS_DIR=\\"${CMAKE_SOURCE_DIR}/config/parts\\")\n'
if text.count(old) != 1:
    print(f"NOT changed. The test_build_apply lines were found {text.count(old)} times, need 1 (run piece 60a first).");  sys.exit(1)
new = text.replace(old, old + 'quad_test(test_payload)\ntarget_compile_definitions(test_payload PRIVATE PARTS_DIR=\\"${CMAKE_SOURCE_DIR}/config/parts\\")\n')
shutil.copy(path, path + ".bak_payload01")
open(path, "w").write(new)
print("CMakeLists.txt : patched")
