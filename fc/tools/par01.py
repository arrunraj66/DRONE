# par01.py: registers test_param_info (piece M5) in CMakeLists.txt. Checks first; changes nothing if already there or the anchor is missing.
import shutil, sys
p = "CMakeLists.txt"
s = open(p).read()
if "quad_test(test_param_info" in s:
    print("already patched"); sys.exit(0)
anchor = "  quad_test(test_mavlink hal_sim flight mavlink_link)\n"
if s.count(anchor) != 1:
    print("anchor not found exactly once; nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_par01")
s = s.replace(anchor, anchor + "  quad_test(test_param_info flight mavlink_link)   # piece M5: parameter descriptions, search and .param files\n")
open(p, "w").write(s)
print("patched CMakeLists.txt")
