// show_baro: shows what YOUR barometer numbers do. A small lift goes up and down while the simulated chip measures it,
// and the flight-side height reader (BaroHeight) turns the readings into heights, exactly as the flight code would.
// Usage: show_baro [--vehicle path] [--sim path] [--seed n] [--csv file] [--svg file]
// The numbers come from your two config files (baro.* keys). Nothing in your files is changed.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "baro_height.h"
#include "baro_model.h"
#include "sensors.h"

// The lift: still for 2 s, up at 2 m/s for 5 s (to 10 m), hold 3 s, down at 2 m/s for 5 s, still for 5 s. Total 20 s.
static double true_height(double t) {
    if (t < 2) return 0;
    if (t < 7) return 2.0 * (t - 2);
    if (t < 10) return 10;
    if (t < 15) return 10 - 2.0 * (t - 10);
    return 0;
}
struct Row { double t, truth, reading, error; };

static std::string chart(const std::vector<Row>& rows, bool error_chart, double lo, double hi, int height_rows) {
    const int cols = 80;
    std::vector<std::string> grid(height_rows, std::string(cols, ' '));
    auto put = [&](double t, double v, char c) {
        int x = std::min(cols - 1, (int)(t / 20.0 * cols));
        int y = (int)std::lround((hi - v) / (hi - lo) * (height_rows - 1));
        if (y >= 0 && y < height_rows) grid[y][x] = c;
    };
    for (const auto& r : rows) { if (!error_chart) put(r.t, r.truth, '.'); }
    for (const auto& r : rows) put(r.t, error_chart ? r.error : r.reading, '*');
    std::string out;
    for (int y = 0; y < height_rows; ++y) {
        char label[16];  std::snprintf(label, sizeof label, "%6.2f |", hi - (hi - lo) * y / (height_rows - 1));
        out += std::string(label) + grid[y] + "\n";
    }
    out += "       +" + std::string(cols, '-') + "\n        0 s" + std::string(cols - 12, ' ') + "20 s\n";
    return out;
}
static void svg_panel(FILE* f, const std::vector<Row>& rows, bool error_chart, double lo, double hi, int top, const char* title) {
    const int left = 60, w = 700, h = 200;
    std::fprintf(f, "<text x=\"%d\" y=\"%d\" font-size=\"14\">%s</text>\n", left, top - 8, title);
    std::fprintf(f, "<rect x=\"%d\" y=\"%d\" width=\"%d\" height=\"%d\" fill=\"none\" stroke=\"#999\"/>\n", left, top, w, h);
    for (int i = 0; i <= 4; ++i) {
        const double v = hi - (hi - lo) * i / 4.0;  const int y = top + h * i / 4;
        std::fprintf(f, "<line x1=\"%d\" y1=\"%d\" x2=\"%d\" y2=\"%d\" stroke=\"#ddd\"/><text x=\"%d\" y=\"%d\" font-size=\"11\" text-anchor=\"end\">%.2f</text>\n", left, y, left + w, y, left - 6, y + 4, v);
    }
    auto pts = [&](bool truth) {
        std::string s;  char b[48];
        for (const auto& r : rows) { std::snprintf(b, sizeof b, "%.1f,%.1f ", left + r.t / 20.0 * w, top + (hi - (truth ? r.truth : (error_chart ? r.error : r.reading))) / (hi - lo) * h);  s += b; }
        return s;
    };
    if (!error_chart) std::fprintf(f, "<polyline fill=\"none\" stroke=\"#888\" stroke-width=\"2\" points=\"%s\"/>\n", pts(true).c_str());
    std::fprintf(f, "<polyline fill=\"none\" stroke=\"#1f6feb\" stroke-width=\"1\" points=\"%s\"/>\n", pts(false).c_str());
}

int main(int argc, char** argv) {
    std::string vehicle = "config/vehicle.cfg", sim = "config/sim_sensors.cfg", csv, svg;
    long seed_override = -1;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--vehicle" && i + 1 < argc) vehicle = argv[++i];
        else if (a == "--sim" && i + 1 < argc) sim = argv[++i];
        else if (a == "--seed" && i + 1 < argc) seed_override = std::atol(argv[++i]);
        else if (a == "--csv" && i + 1 < argc) csv = argv[++i];
        else if (a == "--svg" && i + 1 < argc) svg = argv[++i];
        else { std::puts("usage: show_baro [--vehicle path] [--sim path] [--seed n] [--csv file] [--svg file]"); return 2; }
    }
    try {
        Cfg vc(vehicle), sc(sim);
        BaroParams bp = BaroParams::from_cfg(sc);
        const double rate = baro_rate_from_cfg(vc);
        const uint64_t seed = seed_override >= 0 ? (uint64_t)seed_override : seed_from_cfg(sc);
        const double slope = (atmosphere::pressure_at(0, bp.ground_pa) - atmosphere::pressure_at(1, bp.ground_pa));   // pascals per metre near the ground

        std::printf("show_baro: what your barometer numbers do (files: %s, %s)\n", vehicle.c_str(), sim.c_str());
        std::printf("  chip rate %.0f readings/s   noise %.2f Pa (= %.3f m, one standard deviation)   drift %.2f Pa/sqrt(s)   delay %.3f s   ground %.0f Pa\n",
                    rate, bp.noise_pa, bp.noise_pa / slope, bp.drift_pa_per_sqrt_s, bp.delay_s, bp.ground_pa);
        std::printf("  one metre of height is %.2f Pa here. The lift: still 2 s, up at 2 m/s for 5 s (to 10 m), hold 3 s, down 5 s, still 5 s.\n\n", slope);

        BaroModel chip(bp, rate, seed);
        BaroHeight reader;
        std::vector<Row> rows;
        uint64_t last_t = 0;
        for (uint64_t t = 2500; t <= 20000000ULL; t += 2500) {                      // the flight loop at 400 Hz
            const double ts = (double)t * 1e-6, h = true_height(ts);
            if (chip.update(t, h)) {
                reader.update(chip.sample());
                last_t = chip.sample().t_us;
                if (reader.ready()) rows.push_back({(double)last_t * 1e-6, h, reader.height_m(), reader.height_m() - h});
            }
        }
        std::printf("  time(s)  true(m)  reading(m)  error(m)\n");
        double next = 0.5;
        for (const auto& r : rows) if (r.t >= next - 1e-9) { std::printf("  %6.1f  %7.2f  %10.2f  %8.3f\n", r.t, r.truth, r.reading, r.error);  next += 0.5; }

        // summaries
        auto stats = [&](double t0, double t1, double& mean, double& rms, double& sd) {
            double s = 0, q = 0;  int n = 0;
            for (const auto& r : rows) if (r.t >= t0 && r.t < t1) { s += r.error;  q += r.error * r.error;  ++n; }
            mean = n ? s / n : 0;  rms = n ? std::sqrt(q / n) : 0;
            double v = 0;  for (const auto& r : rows) if (r.t >= t0 && r.t < t1) v += (r.error - mean) * (r.error - mean);
            sd = n > 1 ? std::sqrt(v / (n - 1)) : 0;
        };
        double m1, r1, s1, m2, r2, s2;  double peak = 0;
        stats(0.6, 2.0, m1, r1, s1);  stats(2.5, 7.0, m2, r2, s2);
        for (const auto& r : rows) peak = std::max(peak, std::fabs(r.error));
        std::printf("\nHeight (. = true, * = what the flight code reads):\n%s", chart(rows, false, -1, 11, 13).c_str());
        std::printf("\nError = reading minus truth, in metres (the noise band):\n%s", chart(rows, true, -0.6, 0.6, 13).c_str());
        std::printf("\nWhat to read from this:\n");
        std::printf("  standing still (0.6 to 2 s): the reading is off by %.3f m rms (the chip noise alone is %.3f m)\n", r1, bp.noise_pa / slope);
        std::printf("  average error while still: %.3f m (the reference pressure is learned from only %d noisy readings, and the slow wander starts at once)\n", m1, BaroHeightParams{}.reference_samples);
        std::printf("  climbing at 2 m/s (2.5 to 7 s): the average error moves by %.3f m compared with standing still; the delay of %.3f s alone would move it by %.3f m\n",
                    m2 - m1, bp.delay_s, -2.0 * bp.delay_s);
        std::printf("     (when the two differ a lot and the delay is small, the difference is mostly the random wander, not the delay: try baro.delay_s = 0.25 in a copy of your file to see a real lag)\n");
        std::printf("  worst error over the whole lift: %.3f m\n", peak);
        std::printf("  slow wander: after 60 s the drift is typically %.2f Pa = %.2f m (not visible in this 20 s lift)\n",
                    bp.drift_pa_per_sqrt_s * std::sqrt(60.0), bp.drift_pa_per_sqrt_s * std::sqrt(60.0) / slope);
        std::printf("RESULT rest_rms_m=%.6f rest_mean_error_m=%.6f climb_shift_m=%.6f peak_error_m=%.6f readings=%zu\n", r1, m1, m2 - m1, peak, rows.size());

        if (!csv.empty()) {
            FILE* f = std::fopen(csv.c_str(), "w");
            if (!f) { std::printf("ERROR   cannot write %s\n", csv.c_str()); return 1; }
            std::fprintf(f, "time_s,true_height_m,reading_height_m,error_m\n");
            for (const auto& r : rows) std::fprintf(f, "%.4f,%.6f,%.6f,%.6f\n", r.t, r.truth, r.reading, r.error);
            std::fclose(f);  std::printf("wrote %s\n", csv.c_str());
        }
        if (!svg.empty()) {
            FILE* f = std::fopen(svg.c_str(), "w");
            if (!f) { std::printf("ERROR   cannot write %s\n", svg.c_str()); return 1; }
            std::fprintf(f, "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"780\" height=\"520\" font-family=\"sans-serif\">\n<rect width=\"780\" height=\"520\" fill=\"white\"/>\n");
            svg_panel(f, rows, false, -1, 11, 30, "Height in metres: grey = true, blue = what the flight code reads");
            svg_panel(f, rows, true, -0.6, 0.6, 290, "Error in metres (reading minus truth)");
            std::fprintf(f, "<text x=\"60\" y=\"515\" font-size=\"11\">time 0 to 20 s. Chip numbers: noise %.2f Pa, drift %.2f Pa/sqrt(s), delay %.3f s, rate %.0f Hz</text>\n</svg>\n", bp.noise_pa, bp.drift_pa_per_sqrt_s, bp.delay_s, rate);
            std::fclose(f);  std::printf("wrote %s (open it in a web browser)\n", svg.c_str());
        }
        return 0;
    } catch (const std::exception& e) { std::printf("ERROR   %s\n", e.what()); return 1; }
}
