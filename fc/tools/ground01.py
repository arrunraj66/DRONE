# ground01.py: the drone now waits on the ground with its motors off. Z (or gamepad stick up) takes off to 3 m and holds there.
# Before this, every start and restart put it in the air, already flying. Checks every anchor; changes nothing if one is missing.
import shutil, sys
V = "viewer/flight_viewer.cpp"
s = open(V).read()
if "z_wait" in s:
    print("already patched"); sys.exit(0)

def swap(old, new):
    global s
    if s.count(old) != 1:
        print("anchor not found exactly once:\n  " + old.strip()[:80] + "\nnothing changed"); sys.exit(1)
    s = s.replace(old, new)

swap("    auto restart = [&]() {                          // new world, new flight code, drone hovering 3 m up\n",
     "    bool z_wait = false;                            // Z was used to take off: let go before it counts as throttle\n"
     "    auto restart = [&]() {                          // new world, new flight code, drone waiting on the ground, motors off\n")
swap("        prig.reload();  pdrop = payload::Drop();                                  // the load is back on its hook\n",
     "        prig.reload();  pdrop = payload::Drop();                                  // the load is back on its hook\n"
     "        if (qp.leg_drop_m > 0) {                    // on its feet, squashed by its own weight, motors still\n"
     "            hal->sim().set_motor_speed_to(0);  hal->sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};\n"
     "            hal->write_motors(MotorCommand{});  flight->disarm();\n"
     "        }                                           // (a drone with no feet still starts in the air)\n")
pad = "        if (play.gamepad(roll_t, pitch_t, yaw_rate, STICK)) flight->fly_by_stick();\n"
has_pad = pad in s
old_z = "        if (held(GLFW_KEY_Z) || held(GLFW_KEY_X)) flight->fly_by_stick();\n"
up = "held(GLFW_KEY_Z) || play.pad_throttle > 0.02" if has_pad else "held(GLFW_KEY_Z)"
takeoff = ("        {   const bool up = " + up + ";\n"
           "            if (up && !flight->armed()) { flight->takeoff_to(START_HEIGHT);  z_wait = true; }      // one press: climb to 3 m and stay\n"
           "            if (!up) z_wait = false; }\n")
if has_pad:
    swap(pad, "        const bool pad_moved = play.gamepad(roll_t, pitch_t, yaw_rate, STICK);\n" + takeoff + "        if (pad_moved && !z_wait) flight->fly_by_stick();\n")
    swap(old_z, "        if ((held(GLFW_KEY_Z) && !z_wait) || held(GLFW_KEY_X)) flight->fly_by_stick();\n")
else:
    swap(old_z, takeoff + "        if ((held(GLFW_KEY_Z) && !z_wait) || held(GLFW_KEY_X)) flight->fly_by_stick();\n")
shutil.copy(V, V + ".bak_ground01"); open(V, "w").write(s)
print("patched " + V + (" (with gamepad)" if has_pad else " (without gamepad)"))
