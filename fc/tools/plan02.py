# plan02.py: registers test_plan_world (piece M6a) in CMakeLists.txt. Checks first; changes nothing if already there or the anchor is missing.
import shutil, sys
p = "CMakeLists.txt"
s = open(p).read()
if "quad_test(test_plan_world" in s:
    print("already patched"); sys.exit(0)
anchor = "quad_test(test_plan)    # piece M3: waypoint plan logic of the ground station (header only)\n"
if s.count(anchor) != 1:
    print("anchor not found exactly once (is plan01.py done?); nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_plan02")
s = s.replace(anchor, anchor + "quad_test(test_plan_world)    # piece M6a: warnings from the simulated world (buildings, trees, no-fly circles)\n")
open(p, "w").write(s)
print("patched CMakeLists.txt")
