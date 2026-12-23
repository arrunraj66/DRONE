# terr01.py: registers test_terrain (piece M6c) in CMakeLists.txt. Checks first; changes nothing if already there or the anchor is missing.
import shutil, sys
p = "CMakeLists.txt"
s = open(p).read()
if "quad_test(test_terrain" in s:
    print("already patched"); sys.exit(0)
anchor = "quad_test(test_tiles)    # piece M6b: map tile maths and the picture reader\n"
if s.count(anchor) != 1:
    print("anchor not found exactly once (is tile01.py done?); nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_terr01")
s = s.replace(anchor, anchor + "quad_test(test_terrain)    # piece M6c: ground height grid and the plan warnings from it\n")
open(p, "w").write(s)
print("patched CMakeLists.txt")
