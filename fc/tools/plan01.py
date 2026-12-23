# plan01.py: registers test_plan (piece M3) in CMakeLists.txt. Checks first, changes nothing if the line is already there or the anchor is missing.
import shutil, sys
p = "CMakeLists.txt"
s = open(p).read()
if "quad_test(test_plan" in s:
    print("already patched"); sys.exit(0)
anchor = "quad_test(test_mission hal_sim flight)\n"
if s.count(anchor) != 1:
    print("anchor not found exactly once; nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_plan01")
s = s.replace(anchor, anchor + "quad_test(test_plan)    # piece M3: waypoint plan logic of the ground station (header only)\n")
open(p, "w").write(s)
print("patched CMakeLists.txt")
