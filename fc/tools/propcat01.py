#!/usr/bin/env python3
# propcat01.py: piece 62a, adds the test_prop_catalogue test to CMakeLists.txt. Run from ~/drone_cube/fc:  python3 tools/propcat01.py
# Check-first and safe to run twice. A copy is kept as CMakeLists.txt.bak_propcat01. Needs piece 61a first.
import os, shutil, sys
path = "CMakeLists.txt"
if not os.path.exists(path):
    print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ?)");  sys.exit(1)
text = open(path).read()
if "test_prop_catalogue" in text:
    print("test_prop_catalogue already in CMakeLists.txt");  sys.exit(0)
old = 'quad_test(test_payload)\ntarget_compile_definitions(test_payload PRIVATE PARTS_DIR=\\"${CMAKE_SOURCE_DIR}/config/parts\\")\n'
if text.count(old) != 1:
    print(f"NOT changed. The test_payload lines were found {text.count(old)} times, need 1 (run piece 61a first).");  sys.exit(1)
new = text.replace(old, old + 'quad_test(test_prop_catalogue)\ntarget_compile_definitions(test_prop_catalogue PRIVATE PARTS_DIR=\\"${CMAKE_SOURCE_DIR}/config/parts\\")\n')
shutil.copy(path, path + ".bak_propcat01")
open(path, "w").write(new)
print("CMakeLists.txt : patched")
