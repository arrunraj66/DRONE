# vib01.py: piece L3b. Out-of-balance motors shake the simulated IMU; the LAB tab gets a VIBRATION section with a live graph.
# Run install_parts_lab.sh first. Checks every anchor; changes nothing if one is missing.
import os, shutil, sys
for f in ["sim/quadsim/vibration.h", "tests/test_vibration.cpp", "viewer/lab_page.h"]:
    if not os.path.exists(f): print("missing file " + f + " (run install_parts_lab.sh first?); nothing changed"); sys.exit(1)
H, HC, L, V, CM = "hal/hal_sim.h", "hal/hal_sim.cpp", "viewer/lab_page.h", "viewer/flight_viewer.cpp", "CMakeLists.txt"
if "vibration.h" in open(H).read():
    print("already patched"); sys.exit(0)
E = {H: [], HC: [], L: [], V: [], CM: []}
def add(path, old, new): E[path].append((old, new))

add(H, '#include "run_setup.h"\n', '#include "run_setup.h"\n#include "vibration.h"\n')
add(H, "    HalSim(const QuadParams& p, double loop_hz, double physics_dt,\n", "    VibParams vib;                                   // out-of-balance motors (0 = none, as before)\n    HalSim(const QuadParams& p, double loop_hz, double physics_dt,\n")
add(H, "    QuadSim      sim_;\n", "    QuadSim      sim_;\n    QuadParams   frame_;              // mass, inertia and motor places, for the shaking\n    Vibration    shaker_;\n")
add(HC, ": sim_(p), physics_dt_(physics_dt),", ": sim_(p), frame_(p), physics_dt_(physics_dt),")
add(HC, "    imu_.gyro  = mount_.gyro_to_body(imu_model_.gyro(mount_.to_sensor(sim_.s.omega)));\n    imu_.accel = mount_.accel_to_body(imu_model_.accel(mount_.to_sensor(sim_.accel_body())));\n",
'''    Vec3 rate = sim_.s.omega, acc = sim_.accel_body();                          // the true values ...
    // (not in the first half second: a real board lines itself up with gravity before its motors spin)
    if (t_us_ > 500000) shaker_.add(vib, frame_, sim_.s.motor_w, period_us_ * 1e-6, acc, rate);     // ... plus the shaking the chip also feels
    imu_.gyro  = mount_.gyro_to_body(imu_model_.gyro(mount_.to_sensor(rate)));
    imu_.accel = mount_.accel_to_body(imu_model_.accel(mount_.to_sensor(acc)));
''')

add(L, '#include <cmath>\n', '#include <cmath>\n#include <vector>\n#include "implot.h"\n#include "vibration.h"\n')
add(L, "    bool show = true;                       // draw these parts on the 3D drone\n",
'''    bool show = true;                       // draw these parts on the 3D drone
    int view = 0;                           // left panel: 0 = the frame, 1 = vibration
    bool shake = false;                     // out-of-balance motors, felt by the simulated IMU
    float unbalance_gmm = 2;
    double arm_hz = -1;                     // worked out on the panel below
    float ax[400] = {}, ay[400] = {}, az[400] = {};      // the last second of accelerometer readings
    int at = 0, have = 0;
    void record(double x, double y, double z) { ax[at] = (float)x;  ay[at] = (float)y;  az[at] = (float)z;  at = (at + 1) % 400;  if (have < 400) ++have; }
    VibParams vib() const { VibParams v;  v.unbalance_gmm = shake ? unbalance_gmm : 0;  v.arm_hz = arm_hz > 0 ? arm_hz : 0;  return v; }
    double level(const float* a) const {     // how far the readings swing about their average, m/s^2 (root mean square)
        if (have < 2) return 0;
        double m = 0, q = 0;
        for (int i = 0; i < have; ++i) m += a[i];
        m /= have;
        for (int i = 0; i < have; ++i) q += (a[i] - m) * (a[i] - m);
        return std::sqrt(q / have);
    }
''')
add(L, '        heading("MATERIAL");\n',
'''        if (ImGui::RadioButton("Arm and frame", u.view == 0)) u.view = 0;
        ImGui::SameLine();
        if (ImGui::RadioButton("Vibration", u.view == 1)) u.view = 1;
        if (u.view == 1) {
        heading("OUT OF BALANCE");
        ImGui::Separator();
        ImGui::Checkbox("Motors out of balance (the sensors feel it)", &u.shake);
        ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::SliderFloat("##unb", &u.unbalance_gmm, 0.5f, 20.0f, "%.1f gram mm off centre");
        const double lx = u.level(u.ax), ly = u.level(u.ay), lz = u.level(u.az), worst = std::max(lx, std::max(ly, lz));
        heading("WHAT THE ACCELEROMETER FEELS");
        ImGui::Separator();
        ImGui::TextColored(worst < 30 ? C.green : worst < 60 ? C.amber : red, "shaking  x %.2f  y %.2f  z %.2f m/s2", lx, ly, lz);
        ImGui::TextDisabled("below 30 is low, above 60 is very high");
        if (u.have == 400 && ImPlot::BeginPlot("##vibplot", ImVec2(-FLT_MIN, 200 * s), ImPlotFlags_NoMouseText)) {
            ImPlot::SetupAxes("last second", "m/s2", ImPlotAxisFlags_NoTickLabels);
            static float t[400], za[400];
            double mean = 0, span = 1;                                              // never zoom in closer than 1 m/s2
            for (int i = 0; i < 400; ++i) mean += u.az[i] / 400.0;
            for (int i = 0; i < 400; ++i) { t[i] = (float)i;  za[i] = u.az[(u.at + i) % 400] - (float)mean;  span = std::max(span, 1.2 * std::fabs(za[i])); }     // oldest first
            ImPlot::SetupAxisLimits(ImAxis_X1, 0, 399, ImGuiCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, -span, span, ImGuiCond_Always);
            ImPlot::PlotLine("up-down", t, za, 400);
            ImPlot::EndPlot();
        }
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("The arm shakes by itself at %.0f Hz (from the arm chosen on 'Arm and frame'). The flight code reads these same shaken values.", u.arm_hz > 0 ? u.arm_hz : 0.0);
        ImGui::PopTextWrapPos();
        } else {
        heading("MATERIAL");
''')
add(L, 'The frame mass here is a rough estimate.");  ImGui::PopTextWrapPos();\n', 'The frame mass here is a rough estimate.");  ImGui::PopTextWrapPos();\n        }\n')
add(L, "        const lab::Result r = lab::arm(u.arm, mat, force > 0 ? force : 0, motor_g);\n", "        const lab::Result r = lab::arm(u.arm, mat, force > 0 ? force : 0, motor_g);\n        u.arm_hz = r.natural_hz;\n")

add(V, "            hal->tick();                            // the world moves one flight tick and makes a new IMU sample\n",
"            hal->vib = labui.vib();\n            hal->tick();                            // the world moves one flight tick and makes a new IMU sample\n            {   const ImuSample is = hal->read_imu();  labui.record(is.accel.x, is.accel.y, is.accel.z); }\n")

line = [l for l in open(CM).read().split("\n") if l.startswith("quad_test(test_arm_lab")]
if len(line) != 1: print("test_arm_lab line not found in CMakeLists.txt; nothing changed"); sys.exit(1)
add(CM, line[0], line[0] + "\nquad_test(test_vibration hal_sim flight)        # piece L3b: motor shaking")

new = {}
for path, edits in E.items():
    s = open(path).read()
    for old, rep in edits:
        if s.count(old) != 1:
            print("anchor not found exactly once in " + path + ":\n  " + old.strip()[:80] + "\nnothing changed"); sys.exit(1)
        s = s.replace(old, rep)
    new[path] = s
for path, s in new.items():
    shutil.copy(path, path + ".bak_vib01"); open(path, "w").write(s)
print("patched " + ", ".join(sorted(new)))
