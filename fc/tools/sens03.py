# sens03.py: registers test_sensor_view (piece M7b) in CMakeLists.txt, on the line after test_tlog. Changes nothing if already there or the anchor is missing.
import shutil, sys
p = "CMakeLists.txt"
lines = open(p).read().split("\n")
if any("quad_test(test_sensor_view" in l for l in lines):
    print("already patched"); sys.exit(0)
at = [i for i, l in enumerate(lines) if "quad_test(test_tlog" in l]
if len(at) != 1:
    print("the test_tlog line was not found exactly once (is logs02.py done?); nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_sens03")
lines.insert(at[0] + 1, "quad_test(test_sensor_view mavlink_link)          # piece M7b: live sensor readings")
open(p, "w").write("\n".join(lines))
print("patched CMakeLists.txt")
