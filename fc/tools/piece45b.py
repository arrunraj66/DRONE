#!/usr/bin/env python3
# piece 45b: M_PI is not defined by the ARM compiler in strict C++17; use the number itself.
# Safe: changed only if the old text is found exactly once; already-changed files are skipped.
import sys, shutil
path = 'vehicle/quad/flight.cpp'
old = 'err = std::remainder(err, 2 * M_PI);                                   // the short way round'
new = 'err = std::remainder(err, 6.283185307179586);                         // the short way round (2 pi; M_PI is not defined by every compiler)'
s = open(path).read()
if new in s:
    print(path, ": already applied, skipped"); sys.exit(0)
if s.count(old) != 1:
    print(path, ": expected 1 match, found", s.count(old)); sys.exit(1)
shutil.copy(path, path + ".bak_piece45b")
open(path, "w").write(s.replace(old, new))
print(path, ": patched (backup", path + ".bak_piece45b)")
