# tools/batch3.py: KML, log compare, voice, calibration, the board as autopilot. Checks everything first, then writes.
import runpy, shutil, sys, os
def load(name):
    return runpy.run_path(os.path.join(os.path.dirname(os.path.abspath(__file__)), name + ".py"))["H"]
H = []
H += load('batch3_part1')
H += load('batch3_part2')
H += load('batch3_part3')
H += load('batch3_part4')
text = {}
for p, old, new in H:
    if p not in text:
        text[p] = open(p, encoding="utf-8").read()
if "test_batch3" in text["CMakeLists.txt"]:
    sys.exit("already patched")
for p, old, new in H:
    if text[p].count(old) != 1:
        sys.exit("STOP, nothing changed: did not find exactly once in %s: %r" % (p, old[:120]))
    text[p] = text[p].replace(old, new)
for p, t in text.items():
    shutil.copy(p, p + ".bak_batch3")
    open(p, "w", encoding="utf-8").write(t)
    print("patched", p)
