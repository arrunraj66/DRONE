// flight_fit: fly your own drone once, write down six numbers, and get the simulator's numbers out of them.
// Without --apply it only SHOWS what would change. With --apply it keeps a copy first (vehicle.cfg.bak_fit).
// Usage: flight_fit --mass kg --hover 0..1 [--speed m/s --lean deg] [--volts V --amps A] [--vehicle path] [--apply]
//   --mass    the whole drone as flown, with its battery
//   --hover   the stick position that held a steady hover (0.43, not 43)
//   --speed   a steady level speed you flew at, and
//   --lean    how far it leaned over to hold that speed      -> these two give the drag
//   --volts   what the pack read while hovering, and
//   --amps    what it was drawing                            -> these two give the watts per newton
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>
#include "flight_fit.h"
#include "frame.h"
#include "quadsim.h"
#include "vehicle_check.h"

int main(int argc, char** argv) {
    std::string path = "config/vehicle.cfg";
    FlightMeasured m;  bool apply = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> const char* { if (i + 1 >= argc) { std::printf("%s needs a number\n", a.c_str());  std::exit(2); }  return argv[++i]; };
        if (a == "--mass") m.mass_kg = std::atof(next());
        else if (a == "--hover") m.hover_throttle = std::atof(next());
        else if (a == "--speed") m.speed_mps = std::atof(next());
        else if (a == "--lean") m.lean_deg = std::atof(next());
        else if (a == "--volts") m.volts = std::atof(next());
        else if (a == "--amps") m.amps = std::atof(next());
        else if (a == "--vehicle") path = next();
        else if (a == "--apply") apply = true;
        else { std::printf("unexpected argument: %s\nusage: flight_fit --mass kg --hover 0..1 [--speed m/s --lean deg] [--volts V --amps A] [--vehicle path] [--apply]\n", a.c_str());  return 2; }
    }
    try {
        std::vector<std::string> lines;
        { std::ifstream f(path);  if (!f) { std::printf("cannot open %s (run this from the fc folder, or give --vehicle)\n", path.c_str());  return 1; }
          std::string l;  while (std::getline(f, l)) lines.push_back(l); }
        const Cfg now(path);
        if (m.mass_kg <= 0) m.mass_kg = now.num("body.mass_kg");
        const FlightFit f = fit_flight(m);

        std::printf("\nfrom your flight: %.3f kg hovering at %.3f throttle", m.mass_kg, m.hover_throttle);
        if (f.has_drag)  std::printf(", leaning %.1f deg at %.1f m/s", m.lean_deg, m.speed_mps);
        if (f.has_power) std::printf(", %.1f V at %.1f A", m.volts, m.amps);
        std::printf("\n\n  %-26s %12s  %12s\n", "", "in the file", "from the flight");
        auto row = [&](const char* key, double was, double is) {
            std::printf("  %-26s %12.5g  %12.5g%s\n", key, was, is,
                        std::fabs(is - was) > 1e-9 * std::max(1.0, std::fabs(was)) ? "   <- changes" : "");
        };
        row("body.mass_kg", now.num("body.mass_kg"), m.mass_kg);
        row("motor.max_thrust_n", now.num("motor.max_thrust_n"), f.max_thrust_n);
        if (f.has_drag)  row("drag.body_cda_m2", now.has("drag.body_cda_m2") ? now.num("drag.body_cda_m2") : 0, f.body_cda_m2);
        if (f.has_power) row("battery.watts_per_newton", now.has("battery.watts_per_newton") ? now.num("battery.watts_per_newton") : 0, f.watts_per_newton);

        std::printf("\n  thrust to weight   %.2f\n", f.thrust_to_weight);
        if (f.has_power) {
            std::printf("  hover power        %.0f W\n", f.hover_watts);
            if (now.has("battery.capacity_ah") && now.num("battery.capacity_ah") > 0 && m.volts > 0)
                std::printf("  hover time         about %.0f min on a %.1f Ah pack\n",
                            60 * now.num("battery.capacity_ah") / m.amps, now.num("battery.capacity_ah"));
        }
        const std::string w = fit_warnings(f);
        if (!w.empty()) std::printf("\n%s", w.c_str());

        // Build the new file in memory, write it to a scratch copy, and let the usual file checks look at it
        // BEFORE anything real is touched. That is the same order frame_calc uses.
        frame::set_value(lines, "body.mass_kg", frame::fmt("%.5g", m.mass_kg));
        frame::set_value(lines, "motor.max_thrust_n", frame::fmt("%.5g", f.max_thrust_n));
        if (f.has_drag)  frame::set_value(lines, "drag.body_cda_m2", frame::fmt("%.4g", f.body_cda_m2));
        if (f.has_power) frame::set_value(lines, "battery.watts_per_newton", frame::fmt("%.4g", f.watts_per_newton));

        const std::string tmp = "/tmp/flight_fit_candidate.cfg";
        { std::ofstream out(tmp);  for (const auto& l : lines) out << l << "\n"; }
        const CheckReport r = check_vehicle(Cfg(tmp));
        for (const auto& s2 : r.warnings) std::printf("  warning: %s\n", s2.c_str());
        for (const auto& s2 : r.errors)   std::printf("  ERROR:   %s\n", s2.c_str());
        if (!r.ok()) { std::puts("\nthose numbers fail the file checks: nothing was written.\n");  return 1; }

        if (!apply) { std::printf("\nnothing written. Add --apply to put these into %s\n\n", path.c_str());  return 0; }
        { std::ifstream src(path, std::ios::binary);  std::ofstream bak(path + ".bak_fit", std::ios::binary);  bak << src.rdbuf(); }
        { std::ofstream out(path);  for (const auto& l : lines) out << l << "\n"; }
        std::printf("\nwritten to %s (the old file is kept as %s.bak_fit)\n\n", path.c_str(), path.c_str());
        return 0;
    } catch (const std::exception& e) {
        std::printf("\n%s\n\n", e.what());
        return 1;
    }
}
