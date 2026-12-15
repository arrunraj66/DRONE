#!/usr/bin/env python3
# piece 30c: calm the Vehicle sliders. Restart the flight only when the mouse lets go, and keep the drone
# the same size on screen when the arm grows (the camera steps back with it). Safe: needs each old text exactly once.
import sys, re, shutil
path = "viewer/flight_viewer.cpp"
s = open(path).read()
if "cam_dist" in s:
    print(path, ": already applied, skipped"); sys.exit(0)

# the camera line is found by its shape, so small differences in spacing or the number do not matter
m = re.search(r"cam\.z\s*=\s*g\.z\s*\+\s*[0-9.]+f\s*;", s)
if not m:
    print(path, ": cannot find the camera line 'cam.z = g.z + <number>f;'. Show me this:")
    print("    grep -n 'cam.z' viewer/flight_viewer.cpp"); sys.exit(1)
print("camera line found:", m.group(0))
edits = [
 (m.group(0), "cam.z = g.z + (float)cam_dist;"),
 ("    double sim_time = 0, accumulator = 0, yaw_target = 0;\n",
  "    double sim_time = 0, accumulator = 0, yaw_target = 0;\n"
  "    double cam_dist = 2.5;                          // how far behind the drone the camera sits; grows with the arm\n"),
 ("        fp.hover_throttle = hover_throttle(qp);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);\n",
  "        fp.hover_throttle = hover_throttle(qp);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);\n"
  "        cam_dist = 2.5 * std::max(0.5, knobs.arm_m / knobs_file.arm_m);   // a bigger drone is looked at from further away\n"),
 ("            else if (ev.changed) { apply_vehicle(ev.changed, ev.released);  restart(); }",
  "            else if (ev.changed) { apply_vehicle(ev.changed, ev.released);  if (ev.released) restart(); }"),
]
for old, new in edits:
    n = s.count(old)
    if n != 1:
        print(path, ": expected 1 match, found", n, "for:", old[:60].replace("\n", " ")); sys.exit(1)
for old, new in edits: s = s.replace(old, new)
shutil.copy(path, path + ".bak_piece30c")
open(path, "w").write(s)
print(path, ": patched (backup", path + ".bak_piece30c)")
