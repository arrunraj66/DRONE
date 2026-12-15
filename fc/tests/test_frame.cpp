// test_frame: arm length + weight -> motor positions and inertia. The shipped X500 numbers must come out (inertia within 7%), and the sums must obey the physics.
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>
#include "check.h"
#include "frame.h"
#include "quadsim.h"
#include "vehicle_check.h"

static std::vector<std::string> read_lines(const char* path) {
    std::vector<std::string> v;  std::ifstream f(path);  std::string l;
    while (std::getline(f, l)) v.push_back(l);
    return v;
}
static std::string write_lines(const char* name, const std::vector<std::string>& v) {
    const std::string path = std::string("/tmp/test_frame_") + name + ".cfg";
    std::ofstream f(path);  for (const auto& l : v) f << l << "\n";
    return path;
}

int main() {
    std::puts("frame builder checks");
    Cfg file(CFG_PATH);
    { // 1) the shipped X500 numbers are reproduced
        frame::Spec s;  s.arm_m = 0.245;  s.mass_kg = file.num("body.mass_kg");
        frame::Layout L = frame::build_x(s);
        for (int i = 0; i < 4; ++i) {
            const std::string k = "motor" + std::to_string(i);
            CHECK(std::fabs(L.x[i] - file.num(k + ".x_m")) < 2e-5 && std::fabs(L.y[i] - file.num(k + ".y_m")) < 2e-5 && L.spin[i] == file.num(k + ".spin"),
                  (k + ": position and spin agree with the shipped file").c_str());
        }
        const double ex = file.num("body.inertia_x_kgm2"), ez = file.num("body.inertia_z_kgm2");
        std::printf("        (inertia x: estimate %.5f, file %.5f;  z: estimate %.5f, file %.5f)\n", L.ixx, ex, L.izz, ez);
        CHECK(std::fabs(L.ixx - ex) / ex < 0.07 && std::fabs(L.izz - ez) / ez < 0.07, "the inertia estimate is within 7% of the shipped X500 numbers");
    }
    { // 2) a longer arm: the drone is wider, the same weight is harder to turn (about 4x for motors twice as far), and the numbers stay physical
        frame::Spec a, b;  b.arm_m = 2 * a.arm_m;
        frame::Layout La = frame::build_x(a), Lb = frame::build_x(b);
        CHECK(std::fabs(std::hypot(Lb.x[0], Lb.y[0]) - 0.49) < 1e-12, "the motor sits exactly arm_m from the centre");
        CHECK(Lb.ixx > 2.5 * La.ixx, "twice the arm: much harder to roll");
        CHECK(Lb.ixx + Lb.iyy >= Lb.izz && Lb.ixx + Lb.izz >= Lb.iyy, "no inertia is larger than the other two added together");
    }
    { // 3) a heavier drone (same arm) is harder to turn, and the whole set passes the vehicle sanity checks and still hovers
        frame::Spec s;  s.mass_kg = 1.5;  s.arm_m = 0.30;
        frame::Layout L = frame::build_x(s);
        auto lines = read_lines(CFG_PATH);
        frame::apply(lines, L, s.mass_kg);
        Cfg c(write_lines("heavy", lines));
        CHECK(c.num("body.mass_kg") == 1.5 && std::fabs(std::hypot(c.num("motor0.x_m"), c.num("motor0.y_m")) - 0.30) < 1e-4, "the new weight and arm length are in the file");
        CHECK(c.duplicates().empty(), "no key appears twice: the lines were replaced, not added");
        CheckReport r = check_vehicle(c);
        for (const auto& e : r.errors) std::printf("        ERROR %s\n", e.c_str());
        CHECK(r.ok(), "the vehicle sanity checks accept a 1.5 kg drone with a 0.30 m arm");
        QuadParams p = QuadParams::from_cfg(c);
        p.leg_drop_m = 0;                              // this test flies in free space: no feet, no ground (piece 31)
        const double uh = hover_throttle(c);
        QuadSim sim(p);  sim.set_motor_speed_to(uh);
        for (int i = 0; i < 3000; ++i) sim.step({uh, uh, uh, uh}, 0.001);
        CHECK(uh > 0 && uh < 1 && std::fabs(sim.s.pos.z) < 0.01, "it hovers at its own hover throttle");
    }
    { // 3b) the comment on a line survives, and a key the file does not have is refused
        std::vector<std::string> v = {"motor0.x_m  =  0.17324     # front right", "# body.mass_kg = 9", "body.mass_kg = 1.2"};
        frame::set_value(v, "motor0.x_m", "0.3");
        CHECK(v[0] == "motor0.x_m  = 0.3   # front right", "only the value changes: key, spacing style and comment stay");
        frame::set_value(v, "body.mass_kg", "2");
        CHECK(v[1] == "# body.mass_kg = 9" && v[2] == "body.mass_kg = 2", "a commented-out line is left alone");
        bool refused = false;  try { frame::set_value(v, "nothing.here", "1"); } catch (const std::exception&) { refused = true; }
        CHECK(refused, "a key that is not in the file is an error (nothing is added)");
    }
    { // 4) nonsense is refused with a plain message
        auto refused = [](double arm, double mass) { frame::Spec s;  s.arm_m = arm;  s.mass_kg = mass;  try { frame::build_x(s); } catch (const std::exception&) { return true; }  return false; };
        CHECK(refused(0.0, 1.2) && refused(5.0, 1.2) && refused(0.25, 0.0) && refused(0.25, 0.3), "arm 0, arm 5 m, weight 0 and a drone lighter than its motors are all refused");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
