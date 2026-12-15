// show_mag: shows what YOUR compass numbers do. The simulated drone turns slowly once around (level, or tilted if you ask),
// the simulated chip measures the earth's field, and the flight-side heading reader (MagHeading) turns the readings into a heading.
// It is run twice on the same readings: WITHOUT calibration (the offset lines of your vehicle.cfg) and WITH a perfect calibration
// (offset = the metal field of the drone, as if calibration had found it exactly).
// Usage: show_mag [--vehicle path] [--sim path] [--seed n] [--roll deg] [--pitch deg] [--csv file]
// The headings are measured from MAGNETIC north, so the truth shown is the drone's heading minus the declination.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include "mag_heading.h"
#include "mag_model.h"
#include "mount_cfg.h"
#include "sensors.h"

static double wrap_deg(double a) { while (a > 180) a -= 360;  while (a < -180) a += 360;  return a; }
struct Row { double t, truth_deg, err_raw_deg, err_cal_deg; };

int main(int argc, char** argv) {
    std::string vehicle = "config/vehicle.cfg", sim = "config/sim_sensors.cfg", csv;
    long seed_override = -1;  double roll_deg = 0, pitch_deg = 0;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--vehicle" && i + 1 < argc) vehicle = argv[++i];
        else if (a == "--sim" && i + 1 < argc) sim = argv[++i];
        else if (a == "--seed" && i + 1 < argc) seed_override = std::atol(argv[++i]);
        else if (a == "--roll" && i + 1 < argc) roll_deg = std::atof(argv[++i]);
        else if (a == "--pitch" && i + 1 < argc) pitch_deg = std::atof(argv[++i]);
        else if (a == "--csv" && i + 1 < argc) csv = argv[++i];
        else { std::puts("usage: show_mag [--vehicle path] [--sim path] [--seed n] [--roll deg] [--pitch deg] [--csv file]"); return 2; }
    }
    try {
        Cfg vc(vehicle), sc(sim);
        const MagParams mp = MagParams::from_cfg(sc);
        const MagMount mount = mag_mount_from_cfg(vc);
        const double rate = mag_rate_from_cfg(vc);
        const uint64_t seed = seed_override >= 0 ? (uint64_t)seed_override : seed_from_cfg(sc);
        const double D2R = 3.14159265358979 / 180.0;
        MagMount perfect = mount;  perfect.offset = mp.hard_iron_ut;                    // a perfect calibration

        std::printf("show_mag: what your compass numbers do (files: %s, %s)\n", vehicle.c_str(), sim.c_str());
        std::printf("  chip rate %.0f readings/s   earth field %.1f uT along the ground (noise %.2f uT = %.2f deg of heading)   declination %.1f deg   dip %.1f deg\n",
                    rate, mp.horizontal_ut, mp.noise_ut, std::atan2(mp.noise_ut, mp.horizontal_ut) / D2R, mp.declination_deg, mp.inclination_deg);
        std::printf("  metal on the drone (hard iron) x %.2f y %.2f z %.2f uT   offset your vehicle.cfg removes: x %.2f y %.2f z %.2f uT   tilt: roll %.0f pitch %.0f deg\n",
                    mp.hard_iron_ut.x, mp.hard_iron_ut.y, mp.hard_iron_ut.z, mount.offset.x, mount.offset.y, mount.offset.z, roll_deg, pitch_deg);
        std::printf("  The drone turns once around in 20 s (18 deg per second).\n\n");

        MagModel chip(mp, mount, rate, seed);
        MagHeading raw_reader(mount), cal_reader(perfect);
        std::vector<Row> rows;
        for (uint64_t t = 2500; t <= 20000000ULL; t += 2500) {                          // the flight loop at 400 Hz
            const double ts = (double)t * 1e-6, yaw_deg = 18.0 * ts;                    // 0 to 360 degrees
            const Quat q = from_euler(roll_deg * D2R, pitch_deg * D2R, yaw_deg * D2R);
            if (chip.update(t, q)) {
                raw_reader.update(chip.sample());  cal_reader.update(chip.sample());
                const double truth = yaw_deg - mp.declination_deg;                      // heading from MAGNETIC north
                rows.push_back({chip.sample().t_us * 1e-6, wrap_deg(truth),
                                wrap_deg(raw_reader.heading_rad(roll_deg * D2R, pitch_deg * D2R) / D2R - truth),
                                wrap_deg(cal_reader.heading_rad(roll_deg * D2R, pitch_deg * D2R) / D2R - truth)});
            }
        }
        std::printf("  true heading (deg)   error without calibration (deg)   error with calibration (deg)\n");
        double next = 0;
        for (const auto& r : rows) if (r.t >= next - 1e-9) { std::printf("  %17.0f   %31.2f   %27.2f\n", r.truth_deg, r.err_raw_deg, r.err_cal_deg);  next += 20.0 / 12; }

        auto stats = [&](bool cal, double& rms, double& worst) {
            double q = 0;  worst = 0;
            for (const auto& r : rows) { const double e = cal ? r.err_cal_deg : r.err_raw_deg;  q += e * e;  worst = std::max(worst, std::fabs(e)); }
            rms = std::sqrt(q / rows.size());
        };
        double rr, rw, cr, cw;  stats(false, rr, rw);  stats(true, cr, cw);

        // a chart of the two errors against time: o = with calibration, x = without
        const int cols = 72, rowsn = 15;  const double lim = std::max(1.0, std::ceil(std::max(rw, cw)));
        std::vector<std::string> grid(rowsn, std::string(cols, ' '));
        auto put = [&](double t, double v, char c) {
            int x = std::min(cols - 1, (int)(t / 20.0 * cols));
            int y = (int)std::lround((lim - v) / (2 * lim) * (rowsn - 1));
            if (y >= 0 && y < rowsn) grid[y][x] = c;
        };
        for (const auto& r : rows) put(r.t, r.err_raw_deg, 'x');
        for (const auto& r : rows) put(r.t, r.err_cal_deg, 'o');
        std::printf("\nHeading error over one turn, degrees (x = without calibration, o = with calibration):\n");
        for (int y = 0; y < rowsn; ++y) std::printf("%6.1f |%s\n", lim - 2 * lim * y / (rowsn - 1), grid[y].c_str());
        std::printf("       +%s\n        0 s (heading 0)%*s20 s (heading 360)\n", std::string(cols, '-').c_str(), cols - 34, "");

        std::printf("\nWhat to read from this:\n");
        std::printf("  without calibration: the heading is off by %.2f deg rms, worst %.2f deg. The metal field is a fixed push, so the error swings once per turn.\n", rr, rw);
        std::printf("  with a perfect calibration: %.2f deg rms, worst %.2f deg. What is left is the chip noise (about %.2f deg one standard deviation).\n", cr, cw, std::atan2(mp.noise_ut, mp.horizontal_ut) / D2R);
        std::printf("  A heading is only as good as the field along the ground: here %.1f uT; a metal field of %.1f uT can move it by up to about %.1f deg.\n",
                    mp.horizontal_ut, std::hypot(mp.hard_iron_ut.x, mp.hard_iron_ut.y), std::asin(std::min(1.0, std::hypot(mp.hard_iron_ut.x, mp.hard_iron_ut.y) / mp.horizontal_ut)) / D2R);
        std::printf("RESULT raw_rms_deg=%.6f raw_worst_deg=%.6f cal_rms_deg=%.6f cal_worst_deg=%.6f readings=%zu\n", rr, rw, cr, cw, rows.size());

        if (!csv.empty()) {
            FILE* f = std::fopen(csv.c_str(), "w");
            if (!f) { std::printf("ERROR   cannot write %s\n", csv.c_str()); return 1; }
            std::fprintf(f, "time_s,true_heading_deg,error_without_calibration_deg,error_with_calibration_deg\n");
            for (const auto& r : rows) std::fprintf(f, "%.4f,%.4f,%.6f,%.6f\n", r.t, r.truth_deg, r.err_raw_deg, r.err_cal_deg);
            std::fclose(f);  std::printf("wrote %s\n", csv.c_str());
        }
        return 0;
    } catch (const std::exception& e) { std::printf("ERROR   %s\n", e.what()); return 1; }
}
