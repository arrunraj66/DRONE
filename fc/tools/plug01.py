#!/usr/bin/env python3
# plug01.py: piece 64a, adds the test_plugin test to CMakeLists.txt (it links the system's dlopen library). Run from ~/drone_cube/fc:  python3 tools/plug01.py
# Check-first; a copy is kept as CMakeLists.txt.bak_plug01; safe to run twice. Needs piece 63c first.
import shutil, sys

p = "CMakeLists.txt"
OLD = 'quad_test(test_materials_more)\ntarget_compile_definitions(test_materials_more PRIVATE PARTS_DIR=\\"${CMAKE_SOURCE_DIR}/config/parts\\")\n'
NEW = OLD + 'quad_test(test_plugin flight ${CMAKE_DL_LIBS})                  # typed code: needs g++ on the PC while the test runs\ntarget_compile_definitions(test_plugin PRIVATE REPO_DIR=\\"${CMAKE_SOURCE_DIR}\\")\n'
try:
    t = open(p).read()
except OSError:
    print(f"{p} : NOT FOUND (are you in ~/drone_cube/fc ?)");  sys.exit(1)
if "test_plugin" in t:
    print(f"{p} : already done");  sys.exit(0)
if t.count(OLD) != 1:
    print(f"{p} : NOT changed. The test_materials_more lines were found {t.count(OLD)} times, need 1 (run piece 63c first).");  sys.exit(1)
shutil.copy(p, p + ".bak_plug01")
open(p, "w").write(t.replace(OLD, NEW))
print(f"{p} : patched")
