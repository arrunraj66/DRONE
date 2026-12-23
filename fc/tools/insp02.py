# insp02.py: registers test_mav_inspect (piece M6) in CMakeLists.txt. Checks first; changes nothing if already there or the anchor is missing.
import shutil, sys
p = "CMakeLists.txt"
s = open(p).read()
if "quad_test(test_mav_inspect" in s:
    print("already patched"); sys.exit(0)
anchor = "  quad_test(test_param_info flight mavlink_link)   # piece M5: parameter descriptions, search and .param files\n"
if s.count(anchor) != 1:
    print("anchor not found exactly once (is par01.py done?); nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_insp02")
s = s.replace(anchor, anchor + "  quad_test(test_mav_inspect mavlink_link)         # piece M6: the message inspector\n")
open(p, "w").write(s)
print("patched CMakeLists.txt")
