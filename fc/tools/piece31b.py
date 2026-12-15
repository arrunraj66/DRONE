#!/usr/bin/env python3
# piece 31b: the viewer lets the drone land. Until now it clamped the height at 0 and froze the simulator.
# Now the feet from piece 31a hold it up, so you can come down, touch, sit, and take off again.
# Safe: changes nothing unless every old text is found exactly once.
import sys, shutil
path = "viewer/flight_viewer.cpp"
s = open(path).read()
if "touchdown" in s:
    print(path, ": already applied, skipped"); sys.exit(0)
edits = [
 ("    bool on_ground = false;\n",
  "    bool on_ground = false;        // the feet are touching\n"
  "    bool frozen = false;           // only for a drone with NO feet: stop it sinking for ever\n"
  "    bool was_touching = false;\n"),
 ("sim_time = 0;  accumulator = 0;  yaw_target = 0;  on_ground = false;",
  "sim_time = 0;  accumulator = 0;  yaw_target = 0;  on_ground = false;  frozen = false;  was_touching = false;"),
 ("        while (accumulator >= LOOP && !on_ground) {",
  "        while (accumulator >= LOOP && !frozen) {"),
 ("            if (hal->sim().s.pos.z > 0) { hal->sim().s.pos.z = 0; on_ground = true; }\n",
  "            // The ground is part of the physics now (piece 31a): the feet hold the drone up, so the simulator\n"
  "            // keeps running and you can take off again. A drone with no feet in its file still gets stopped\n"
  "            // at ground level, the way the viewer always did it.\n"
  "            if (qp.leg_drop_m > 0) {\n"
  "                const double foot_height = -hal->sim().s.pos.z - qp.leg_drop_m;   // how far the feet are above the ground\n"
  "                on_ground = foot_height < 0.005;\n"
  "                if (on_ground && !was_touching && hal->sim().s.vel.z > 0.3)\n"
  "                    std::printf(\"touchdown at %.2f m/s\\n\", hal->sim().s.vel.z);\n"
  "                was_touching = on_ground;\n"
  "            } else if (hal->sim().s.pos.z > 0) {\n"
  "                hal->sim().s.pos.z = 0;  on_ground = true;  frozen = true;\n"
  "            }\n"),
 ('on_ground ? " | ON THE GROUND (Space = restart)" : ""',
  'on_ground ? (frozen ? " | ON THE GROUND (Space = restart)" : " | ON THE GROUND (Z = take off)") : ""'),
]
for old, new in edits:
    n = s.count(old)
    if n != 1:
        print(path, ": expected 1 match, found", n, "for:", old[:60].replace("\n", " ")); sys.exit(1)
for old, new in edits: s = s.replace(old, new)
shutil.copy(path, path + ".bak_piece31b")
open(path, "w").write(s)
print(path, ": patched (backup", path + ".bak_piece31b)")
