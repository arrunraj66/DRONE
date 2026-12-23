# tile01.py: third_party/stb on the include path, and test_tiles in CMakeLists.txt (piece M6b). Checks first; changes nothing if done or an anchor is missing.
import os, shutil, sys
p = "CMakeLists.txt"
s = open(p).read()
if "quad_test(test_tiles" in s:
    print("already patched"); sys.exit(0)
if not os.path.exists("third_party/stb/stb_image.h"):
    print("third_party/stb/stb_image.h is missing: download it first (curl line in the message); nothing changed"); sys.exit(1)
a1 = "include_directories(libs sim/quadsim hal vehicle/quad tests)\n"
a2 = "quad_test(test_plan_world)    # piece M6a: warnings from the simulated world (buildings, trees, no-fly circles)\n"
if s.count(a1) != 1 or s.count(a2) != 1:
    print("anchors not found exactly once (is plan02.py done?); nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_tile01")
s = s.replace(a1, a1 + "include_directories(SYSTEM third_party/stb)           # piece M6b: stb_image (public domain); SYSTEM = its own warnings are not ours\n")
s = s.replace(a2, a2 + "quad_test(test_tiles)    # piece M6b: map tile maths and the picture reader\n")
open(p, "w").write(s)
print("patched CMakeLists.txt")
