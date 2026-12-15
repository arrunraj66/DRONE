#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include "check.h"
#include "atmosphere.h"
#include "cfg.h"

namespace fs = std::filesystem;
static std::string slurp(const std::string& p) { std::ifstream f(p);  std::stringstream ss;  ss << f.rdbuf();  return ss.str(); }
static void spit(const std::string& p, const std::string& t) { std::ofstream f(p);  f << t; }
static int run(const std::string& args) { return std::system((std::string(SHOW_BARO_TOOL) + " " + args + " > /tmp/test_show_baro_out.txt 2>&1").c_str()); }
struct Result { double rest_rms = -1, rest_mean = 0, climb_shift = 0, peak = 0;  long readings = 0; };
static Result result() {
    Result r;  const std::string out = slurp("/tmp/test_show_baro_out.txt");
    const size_t at = out.find("RESULT ");
    if (at != std::string::npos) std::sscanf(out.c_str() + at, "RESULT rest_rms_m=%lf rest_mean_error_m=%lf climb_shift_m=%lf peak_error_m=%lf readings=%ld", &r.rest_rms, &r.rest_mean, &r.climb_shift, &r.peak, &r.readings);
    return r;
}
// Change the value of one key in a text (the line "key = value ...").
static std::string set_value(std::string text, const std::string& key, const std::string& value) {
    const size_t at = text.find("\n" + key + " ");
    if (at == std::string::npos) throw std::runtime_error("test bug: key not in file: " + key);
    const size_t eq = text.find('=', at), end = text.find('\n', at + 1);
    return text.substr(0, eq + 1) + " " + value + text.substr(end);
}

int main() {
    std::puts("show_baro (the display tool)");
    const std::string T = "/tmp/test_show_baro_dir";
    fs::remove_all(T);  fs::create_directories(T);
    const std::string V = T + "/vehicle.cfg", S = T + "/sim.cfg";
    // Known files, whatever your real numbers are: your files copied, then the barometer numbers set by the test itself.
    auto make = [&](const char* noise, const char* drift, const char* delay, const char* rate) {
        spit(V, set_value(slurp(CFG_PATH), "baro.rate_hz", rate));
        std::string s = slurp(SIM_SENSORS_PATH);
        s = set_value(s, "baro.noise_pa", noise);  s = set_value(s, "baro.drift_pa_per_sqrt_s", drift);  s = set_value(s, "baro.delay_s", delay);
        spit(S, s);
    };
    const std::string sel = " --vehicle " + V + " --sim " + S;
    const double ground = Cfg(SIM_SENSORS_PATH).num("baro.ground_pa");
    const double slope = atmosphere::pressure_at(0, ground) - atmosphere::pressure_at(1, ground);      // pascals per metre

    { // runs on your real files, and changes nothing
        const std::string v0 = slurp(CFG_PATH), s0 = slurp(SIM_SENSORS_PATH);
        const int code = run(std::string("--vehicle ") + CFG_PATH + " --sim " + SIM_SENSORS_PATH);
        const std::string out = slurp("/tmp/test_show_baro_out.txt");
        CHECK(code == 0 && out.find("what your barometer numbers do") != std::string::npos && out.find("What to read from this") != std::string::npos, "it runs on your real files and prints the table, the two charts and the summary");
        CHECK(slurp(CFG_PATH) == v0 && slurp(SIM_SENSORS_PATH) == s0, "it does not change your files");
    }
    { // a perfect chip
        make("0", "0", "0", "50");
        const int code = run(sel);  Result r = result();
        std::printf("        (perfect chip: rest error %.2e m, shift %.2e m, worst %.2e m)\n", r.rest_rms, r.climb_shift, r.peak);
        CHECK(code == 0 && r.rest_rms < 1e-6 && std::fabs(r.climb_shift) < 1e-6 && r.peak < 1e-6, "a perfect chip (no noise, no wander, no delay) reads the true height exactly");
    }
    { // delay only: climbing at 2 m/s with 0.25 s delay the reading is 0.5 m low
        make("0", "0", "0.25", "50");
        const int code = run(sel);  Result r = result();
        std::printf("        (delay 0.25 s at 2 m/s: the reading is %.3f m low while climbing)\n", r.climb_shift);
        CHECK(code == 0 && std::fabs(r.climb_shift + 0.5) < 0.01 && r.rest_rms < 1e-6, "a delay of 0.25 s shows as a 0.5 m lag while climbing at 2 m/s, and nothing while standing still");
    }
    { // noise only: the measured error matches the file
        make("4.0", "0", "0", "50");
        const int code = run(sel);  Result r = result();
        const double expect = 4.0 / slope;
        std::printf("        (noise 4 Pa = %.3f m expected; measured rest error %.3f m)\n", expect, r.rest_rms);
        CHECK(code == 0 && std::fabs(r.rest_rms - expect) < 0.3 * expect, "noise of 4 Pa gives about 4 / (Pa per metre) metres of error while standing still (within 30 %)");
    }
    { // rate
        make("0", "0", "0", "25");
        run(sel);  Result r = result();
        CHECK(r.readings > 470 && r.readings < 480, "the chip rate comes from vehicle.cfg: 25 readings/s gives about half as many readings (476)");
    }
    { // csv and svg
        make("1.2", "0.5", "0.008", "50");
        const int code = run(sel + " --csv " + T + "/o.csv --svg " + T + "/o.svg");  Result r = result();
        const std::string csv = slurp(T + "/o.csv"), svg = slurp(T + "/o.svg");
        long lines = 0;  for (char ch : csv) if (ch == '\n') ++lines;
        size_t polys = 0, pos = 0;  while ((pos = svg.find("<polyline", pos)) != std::string::npos) { ++polys; ++pos; }
        CHECK(code == 0 && lines == r.readings + 1 && csv.rfind("time_s,true_height_m,reading_height_m,error_m", 0) == 0, "the CSV has a header and one row per reading");
        CHECK(svg.rfind("<svg", 0) == 0 && polys == 3 && svg.find("</svg>") != std::string::npos, "the SVG picture is a complete drawing with the three lines (true, reading, error)");
    }
    { // same seed, same picture; other seed, other noise
        make("1.2", "0.5", "0.008", "50");
        run(sel + " --seed 5 --csv " + T + "/a.csv");  run(sel + " --seed 5 --csv " + T + "/b.csv");  run(sel + " --seed 6 --csv " + T + "/c.csv");
        CHECK(slurp(T + "/a.csv") == slurp(T + "/b.csv") && slurp(T + "/a.csv") != slurp(T + "/c.csv"), "the same seed gives the identical readings, another seed gives other noise");
    }
    { // bad numbers are refused with a message
        make("-1", "0", "0", "50");
        const int code = run(sel);
        CHECK(code != 0 && slurp("/tmp/test_show_baro_out.txt").find("ERROR") != std::string::npos, "negative noise in the file is refused with an ERROR line");
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
