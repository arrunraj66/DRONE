#!/usr/bin/env python3
# kalui01.py: piece 64f2a. The viewer plots the attitude the flight code really uses (typed filter if one is flying).
import shutil, sys
p = "viewer/flight_viewer.cpp"
t = open(p).read()
OLD = "flight->estimator().attitude()"
if OLD not in t: print("already done"); sys.exit(0)
assert t.count(OLD) == 3
shutil.copy(p, p + ".bak_kalui01"); open(p, "w").write(t.replace(OLD, "flight->attitude()")); print("patched")
