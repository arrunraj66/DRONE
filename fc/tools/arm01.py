# tools/arm01.py: Arm = motors only idle. Take off is a second step, and climbs gently (0.5 m/s).
import shutil, sys
H, C, V, P = "vehicle/quad/flight.h", "vehicle/quad/flight.cpp", "viewer/flight_viewer.cpp", "viewer/flight_panel.h"
text = {p: open(p, encoding="utf-8").read() for p in (H, C, V, P)}
if "idle_until_takeoff" in text[H]:
    sys.exit("already patched")
def swap(p, old, new):
    if text[p].count(old) != 1:
        sys.exit("STOP, nothing changed: did not find exactly once in %s: %s" % (p, old[:60]))
    text[p] = text[p].replace(old, new)

swap(H, "    double          takeoff_climb = 1.5;",
        "    bool            idle_until_takeoff = false;   // true: after arm the motors only idle until take-off is asked\n"
        "    double          takeoff_climb = 1.5;")
swap(H, "void arm()    { armed_ = true;", "void arm()    { waiting_ = p_.idle_until_takeoff;  armed_ = true;")
swap(H, "bool armed() const { return armed_; }",
        "bool armed() const { return armed_; }\n    bool waiting() const { return armed_ && waiting_; }     // armed, still on the ground")
swap(H, "void takeoff_to(double height_m) { arm();", "void takeoff_to(double height_m) { arm();  waiting_ = false;")
swap(H, "auto_hold_ = false, pos_was_active_ = false;", "auto_hold_ = false, pos_was_active_ = false;\n    bool               waiting_ = false;")
swap(C, "if (imu.valid && armed_) {",
        "if (imu.valid && armed_ && waiting_) {                // armed on the ground: just turn the motors slowly\n"
        "        m.u.fill(p_.motor_min);  have_last_ = false;\n"
        "    } else if (imu.valid && armed_) {")
swap(V, "if (up && !flight->armed()) { flight->takeoff_to(START_HEIGHT);  z_wait = true; }      // one press: climb to 3 m and stay",
        "if (up && !z_wait && !flight->armed()) { flight->arm();  z_wait = true; }                // first press: arm, motors idle\n"
        "            else if (up && !z_wait && flight->waiting()) { flight->takeoff_to(START_HEIGHT);  z_wait = true; }   // second press: take off")
swap(V, "    const double R2D = 180.0 / 3.14159265358979;\n",
        "    fp.idle_until_takeoff = true;  fp.takeoff_climb = 0.5;    // m/s, gentle\n"
        "    const double R2D = 180.0 / 3.14159265358979;\n")
swap(P, "static float wanted = 5.0f;", "static float wanted = 3.0f;")
swap(P, 'if (ImGui::Button("Take off", ImVec2(88, 0))) f.takeoff_to(wanted);',
        'ImGui::BeginDisabled(!f.armed());\n'
        '    if (ImGui::Button("Take off", ImVec2(88, 0))) f.takeoff_to(wanted);\n'
        '    ImGui::EndDisabled();')
swap(P, 'ImGui::TextDisabled("Z and X still fly it by hand");',
        'ImGui::TextDisabled(!f.armed() ? "1. press Arm (or Z)" : f.waiting() ? "2. press Take off (or Z again)" : "Z and X still fly it by hand");')
for p, t in text.items():
    shutil.copy(p, p + ".bak_arm01")
    open(p, "w", encoding="utf-8").write(t)
    print("patched", p)
