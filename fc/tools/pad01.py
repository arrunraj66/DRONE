# tools/pad01.py: the gamepad is OFF until you tick it, and ignored until its sticks have been seen centred.
import shutil, sys
def read(p): return open(p, encoding="utf-8").read()
play, logic, test = "viewer/play.h", "libs/play_logic.h", "tests/test_play.cpp"
text = {p: read(p) for p in (play, logic, test)}
if "PadGate" in text[logic]:
    sys.exit("already patched")
def swap(p, old, new):
    if text[p].count(old) != 1:
        sys.exit("STOP, nothing changed: did not find exactly once in %s: %s" % (p, old[:60]))
    text[p] = text[p].replace(old, new)

swap(logic, "struct Ask { double roll = 0, pitch = 0, yaw_rate = 0, throttle = 0; };",
"""struct Ask { double roll = 0, pitch = 0, yaw_rate = 0, throttle = 0; };
// Some devices that are not gamepads still look like one to Linux, with a "stick" stuck at full. So a gamepad
// counts only after the user switched it on AND all four stick axes have been seen in the middle.
struct PadGate {
    bool use = false, ready = false;
    bool allow(double lx, double ly, double rx, double ry) {
        if (!use) { ready = false;  return false; }
        if (dead(lx) == 0 && dead(ly) == 0 && dead(rx) == 0 && dead(ry) == 0) ready = true;
        return ready;
    }
};""")
swap(play, "bool pad = false;  std::string pad_name;  double pad_throttle = 0;",
           "bool pad = false;  std::string pad_name;  double pad_throttle = 0;  play::PadGate pad_gate;")
swap(play, "pad = true;  pad_name = glfwGetGamepadName(GLFW_JOYSTICK_1);\n",
           "pad = true;  pad_name = glfwGetGamepadName(GLFW_JOYSTICK_1);\n"
           "        if (!pad_gate.allow(g.axes[GLFW_GAMEPAD_AXIS_LEFT_X], g.axes[GLFW_GAMEPAD_AXIS_LEFT_Y], g.axes[GLFW_GAMEPAD_AXIS_RIGHT_X], g.axes[GLFW_GAMEPAD_AXIS_RIGHT_Y])) return false;\n")
swap(play, 'else ImGui::TextDisabled("none found: plug one in (keys still work)");\n',
           'else ImGui::TextDisabled("none found: plug one in (keys still work)");\n'
           '            ImGui::Checkbox("Fly with this gamepad", &pad_gate.use);\n'
           '            if (pad && pad_gate.use && !pad_gate.ready) ImGui::TextColored(k.amber, "waiting: let all sticks go to the middle");\n')
swap(test, '    std::printf("\\n%d passed, %d failed\\n", g_pass, g_fail);',
"""    {   play::PadGate gate;
        CHECK(!gate.allow(0, 0, 0, 0), "gamepad off: ignored");
        gate.use = true;
        CHECK(!gate.allow(0, -1, -1, -1), "stuck sticks: ignored");
        CHECK(gate.allow(0, 0, 0, 0), "seen in the middle");
        CHECK(gate.allow(0, -1, 0, 0), "after that a push counts");
    }
    std::printf("\\n%d passed, %d failed\\n", g_pass, g_fail);""")
for p, t in text.items():
    shutil.copy(p, p + ".bak_pad01")
    open(p, "w", encoding="utf-8").write(t)
    print("patched", p)
