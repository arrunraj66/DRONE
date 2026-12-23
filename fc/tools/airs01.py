# airs01.py: registers test_airspace (piece M6d) in CMakeLists.txt. Checks first; changes nothing if already there or the anchor is missing.
import shutil, sys
p = "CMakeLists.txt"
s = open(p).read()
if "quad_test(test_airspace" in s:
    print("already patched"); sys.exit(0)
anchor = "quad_test(test_terrain)    # piece M6c: ground height grid and the plan warnings from it\n"
if s.count(anchor) != 1:
    print("anchor not found exactly once (is terr01.py done?); nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_airs01")
s = s.replace(anchor, anchor + "quad_test(test_airspace)    # piece M6d: airports, their distance bands and the plan warnings\n")
open(p, "w").write(s)
print("patched CMakeLists.txt")
