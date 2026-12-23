# logs02.py: registers test_tlog (piece M8) in CMakeLists.txt, on the line after test_preflight. Changes nothing if already there or the anchor is missing.
import shutil, sys
p = "CMakeLists.txt"
lines = open(p).read().split("\n")
if any("quad_test(test_tlog" in l for l in lines):
    print("already patched"); sys.exit(0)
at = [i for i, l in enumerate(lines) if "quad_test(test_preflight" in l]
if len(at) != 1:
    print("the test_preflight line was not found exactly once (is setup02.py done?); nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_logs02")
lines.insert(at[0] + 1, "quad_test(test_tlog)                             # piece M8: flight logs")
open(p, "w").write("\n".join(lines))
print("patched CMakeLists.txt")
