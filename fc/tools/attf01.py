#!/usr/bin/env python3
# attf01.py: adds test_att_filter to CMakeLists.txt after test_score
import shutil, sys
p = "CMakeLists.txt"
OLD = 'quad_test(test_score hal_sim flight ${CMAKE_DL_LIBS})\ntarget_compile_definitions(test_score PRIVATE REPO_DIR=\\"${CMAKE_SOURCE_DIR}\\")\n'
NEW = OLD + 'quad_test(test_att_filter hal_sim flight ${CMAKE_DL_LIBS})\ntarget_compile_definitions(test_att_filter PRIVATE REPO_DIR=\\"${CMAKE_SOURCE_DIR}\\")\n'
t = open(p).read()
if "test_att_filter" in t: print("already done"); sys.exit(0)
assert t.count(OLD) == 1
shutil.copy(p, p + ".bak_attf01"); open(p, "w").write(t.replace(OLD, NEW)); print("patched")
