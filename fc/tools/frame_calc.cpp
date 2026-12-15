// frame_calc: type the arm length and the weight, get the motor positions and the inertia worked out, and (with --apply) written into vehicle.cfg.
// Without --apply it only SHOWS what would change. With --apply it first keeps a copy (vehicle.cfg.bak_frame). Nothing else in the file changes.
// Usage: frame_calc [--arm metres] [--mass kg] [--motor-kg kg] [--body-radius m] [--body-height m] [--vehicle path] [--apply]
//   --arm          distance from the centre to each motor (default: what the file has now)
//   --mass         the whole drone, ready to fly (default: what the file has now)
//   --motor-kg     one motor + propeller + arm (default 0.10)
//   --body-radius / --body-height   the middle block of the drone (default 0.08 m each)
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>
#include "frame.h"
#include "quadsim.h"
#include "vehicle_check.h"

int main(int argc, char** argv) {
    std::string path = "config/vehicle.cfg";
    double arm = -1, mass = -1;  frame::Spec s;  bool apply = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> const char* { if (i + 1 >= argc) { std::printf("%s needs a number\n", a.c_str());  std::exit(2); }  return argv[++i]; };
        if (a == "--arm") arm = std::atof(next());
        else if (a == "--mass") mass = std::atof(next());
        else if (a == "--motor-kg") s.motor_unit_kg = std::atof(next());
        else if (a == "--body-radius") s.body_radius_m = std::atof(next());
        else if (a == "--body-height") s.body_height_m = std::atof(next());
        else if (a == "--vehicle") path = next();
        else if (a == "--apply") apply = true;
        else { std::printf("unexpected argument: %s\nusage: frame_calc [--arm m] [--mass kg] [--motor-kg kg] [--body-radius m] [--body-height m] [--vehicle path] [--apply]\n", a.c_str());  return 2; }
    }
    try {
        std::vector<std::string> lines;  { std::ifstream f(path);  if (!f) { std::printf("cannot open %s (run this from the fc folder, or give --vehicle)\n", path.c_str());  return 1; }  std::string l;  while (std::getline(f, l)) lines.push_back(l); }
        const Cfg now(path);
        s.arm_m   = arm  > 0 ? arm  : std::hypot(now.num("motor0.x_m"), now.num("motor0.y_m"));
        s.mass_kg = mass > 0 ? mass : now.num("body.mass_kg");
        const frame::Layout L = frame::build_x(s);
        auto after = lines;  frame::apply(after, L, s.mass_kg);

        std::printf("frame: X layout, arm %.3f m (next motor to next motor %.3f m), weight %.3f kg\n", s.arm_m, 2 * s.arm_m / std::sqrt(2.0), s.mass_kg);
        std::printf("model: 4 motor units of %.3f kg, middle block %.3f kg, radius %.3f m, height %.3f m\n\n", s.motor_unit_kg, s.mass_kg - 4 * s.motor_unit_kg, s.body_radius_m, s.body_height_m);
        std::printf("%-22s %14s   %14s\n", "line in vehicle.cfg", "now", "new");
        const char* keys[] = {"body.mass_kg", "body.inertia_x_kgm2", "body.inertia_y_kgm2", "body.inertia_z_kgm2", "motor0.x_m", "motor0.y_m", "motor1.x_m", "motor1.y_m", "motor2.x_m", "motor2.y_m", "motor3.x_m", "motor3.y_m"};
        const std::string tmp = "/tmp/frame_calc_candidate.cfg";
        { std::ofstream f(tmp);  for (const auto& l : after) f << l << "\n"; }
        const Cfg cand(tmp);
        for (const char* k : keys) std::printf("%-22s %14.6g   %14.6g\n", k, now.num(k), cand.num(k));

        const CheckReport r = check_vehicle(cand);
        const QuadParams p = QuadParams::from_cfg(cand);
        const double tw = 4 * cand.num("motor.max_thrust_n") / (s.mass_kg * 9.80665);
        std::printf("\nthrust to weight: %.2f   (four motors at full throttle / weight; racers 4 and up, camera drones about 2)\n", tw);
        std::printf("hover throttle:   %.3f  (the share of full throttle that just holds it up)\n", hover_throttle(p));
        for (const auto& w : r.warnings) std::printf("WARNING %s\n", w.c_str());
        for (const auto& e : r.errors) std::printf("ERROR   %s\n", e.c_str());
        if (!r.ok()) { std::puts("\nThese numbers fail the sanity checks: nothing was written."); return 1; }
        if (!apply) { std::puts("\n(only showing: add --apply to write these lines into the file)");  return 0; }
        { std::ifstream src(path, std::ios::binary);  std::ofstream bak(path + ".bak_frame", std::ios::binary);  bak << src.rdbuf(); }
        { std::ofstream f(path);  for (const auto& l : after) f << l << "\n"; }
        std::printf("\nwritten to %s (the old file is kept as %s.bak_frame)\n", path.c_str(), path.c_str());
        return 0;
    } catch (const std::exception& e) { std::printf("ERROR   %s\nNothing was changed.\n", e.what());  return 1; }
}
