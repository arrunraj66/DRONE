#!/usr/bin/env python3
# heavy02.py: piece 63b, two more build warnings in libs/build_calc.h (the pack's cell count against the ESC's cell range, and the motor's
# bench-test voltage against the pack voltage) and the test_build_warn test added to CMakeLists.txt. Run from ~/drone_cube/fc:  python3 tools/heavy02.py
# All-or-nothing; copies kept as <file>.bak_heavy02; safe to run twice. Needs piece 63a first.
import os, shutil, sys

CALC = "libs/build_calc.h"
CALC_OLD = '''    o.mass_g = mass;

    double tn = max_thrust_n(lib.db, *m);
'''
CALC_NEW = '''    if (e && cells > 0 && known(e->cells_min) && known(e->cells_max) && (cells < e->cells_min || cells > e->cells_max)) o.warnings.push_back("battery cell count is outside the ESC's cell range");
    if (const MotorTest* bt = lib.db.full_throttle_test(in.motor_id)) if (pack_v > 0 && known(bt->volts) && bt->volts > 0 && std::fabs(bt->volts - pack_v) > 0.15 * bt->volts)
        o.warnings.push_back("the motor's full-throttle test was run at a different voltage than this pack: thrust and current are only a rough guide");
    o.mass_g = mass;

    double tn = max_thrust_n(lib.db, *m);
'''
CM_OLD = 'quad_test(test_heavy_parts)\ntarget_compile_definitions(test_heavy_parts PRIVATE PARTS_DIR=\\"${CMAKE_SOURCE_DIR}/config/parts\\")\n'
CM_NEW = CM_OLD + 'quad_test(test_build_warn)\ntarget_compile_definitions(test_build_warn PRIVATE PARTS_DIR=\\"${CMAKE_SOURCE_DIR}/config/parts\\")\n'

def need(p):
    if not os.path.exists(p):
        print(f"{p} : NOT FOUND (are you in ~/drone_cube/fc ? did you run piece 63a first ?)");  sys.exit(1)
    return open(p).read()

plan = []
c = need(CALC)
if "outside the ESC's cell range" in c: plan.append((CALC, c, c))
elif c.count(CALC_OLD) != 1:
    print(f"{CALC} : NOT changed. The anchor text was found {c.count(CALC_OLD)} times, need 1.");  sys.exit(1)
else: plan.append((CALC, c, c.replace(CALC_OLD, CALC_NEW)))
m = need("CMakeLists.txt")
if "test_build_warn" in m: plan.append(("CMakeLists.txt", m, m))
elif m.count(CM_OLD) != 1:
    print(f"CMakeLists.txt : NOT changed. The test_heavy_parts lines were found {m.count(CM_OLD)} times, need 1 (run piece 63a first).");  sys.exit(1)
else: plan.append(("CMakeLists.txt", m, m.replace(CM_OLD, CM_NEW)))
for p, old, new in plan:
    if new == old: print(f"{p} : already done");  continue
    shutil.copy(p, p + ".bak_heavy02");  open(p, "w").write(new);  print(f"{p} : patched")
print("heavy02: done")
