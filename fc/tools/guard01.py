#!/usr/bin/env python3
# guard01.py: piece 64c, adds the test_guard test to CMakeLists.txt. Run from ~/drone_cube/fc:  python3 tools/guard01.py
# Check-first; a copy is kept as CMakeLists.txt.bak_guard01; safe to run twice. Needs piece 64b first.
import shutil, sys

p = "CMakeLists.txt"
OLD = 'quad_test(test_user_hooks hal_sim flight ${CMAKE_DL_LIBS})\ntarget_compile_definitions(test_user_hooks PRIVATE REPO_DIR=\\"${CMAKE_SOURCE_DIR}\\")\n'
NEW = OLD + 'quad_test(test_guard hal_sim flight ${CMAKE_DL_LIBS})\ntarget_compile_definitions(test_guard PRIVATE REPO_DIR=\\"${CMAKE_SOURCE_DIR}\\")\n'
try:
    t = open(p).read()
except OSError:
    print(f"{p} : NOT FOUND (are you in ~/drone_cube/fc ?)");  sys.exit(1)
if "test_guard" in t:
    print(f"{p} : already done");  sys.exit(0)
if t.count(OLD) != 1:
    print(f"{p} : NOT changed. The test_user_hooks lines were found {t.count(OLD)} times, need 1 (run piece 64b first).");  sys.exit(1)
shutil.copy(p, p + ".bak_guard01")
open(p, "w").write(t.replace(OLD, NEW))
print(f"{p} : patched")
