#!/usr/bin/env python3
# ucode01.py: piece 64d1, adds the test_user_code test to CMakeLists.txt. Run from ~/drone_cube/fc:  python3 tools/ucode01.py
# Check-first; a copy is kept as CMakeLists.txt.bak_ucode01; safe to run twice. Needs piece 64c first.
import shutil, sys

p = "CMakeLists.txt"
OLD = 'quad_test(test_guard hal_sim flight ${CMAKE_DL_LIBS})\ntarget_compile_definitions(test_guard PRIVATE REPO_DIR=\\"${CMAKE_SOURCE_DIR}\\")\n'
NEW = OLD + 'quad_test(test_user_code hal_sim flight ${CMAKE_DL_LIBS})\ntarget_compile_definitions(test_user_code PRIVATE REPO_DIR=\\"${CMAKE_SOURCE_DIR}\\")\n'
try:
    t = open(p).read()
except OSError:
    print(f"{p} : NOT FOUND (are you in ~/drone_cube/fc ?)");  sys.exit(1)
if "test_user_code" in t:
    print(f"{p} : already done");  sys.exit(0)
if t.count(OLD) != 1:
    print(f"{p} : NOT changed. The test_guard lines were found {t.count(OLD)} times, need 1 (run piece 64c first).");  sys.exit(1)
shutil.copy(p, p + ".bak_ucode01")
open(p, "w").write(t.replace(OLD, NEW))
print(f"{p} : patched")
