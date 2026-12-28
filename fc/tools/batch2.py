# tools/batch2.py: mission actions, rally points, no-go fences, the DATA map. Checks everything first, then writes.
import runpy, shutil, sys, os
def load(name):
    return runpy.run_path(os.path.join(os.path.dirname(os.path.abspath(__file__)), name + ".py"))["H"]
H = []
H += load('batch2_part1')
H += load('batch2_part2')
H += load('batch2_part3')
H += load('batch2_part4')
H += load('batch2_part5')
text = {}
for p, old, new in H:
    if p not in text:
        text[p] = open(p, encoding="utf-8").read()
if "test_batch2" in text["CMakeLists.txt"]:
    sys.exit("already patched")
for p, old, new in H:
    if text[p].count(old) != 1:
        sys.exit("STOP, nothing changed: did not find exactly once in %s: %r" % (p, old[:120]))
    text[p] = text[p].replace(old, new)
for p, t in text.items():
    shutil.copy(p, p + ".bak_batch2")
    open(p, "w", encoding="utf-8").write(t)
    print("patched", p)
