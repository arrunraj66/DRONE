#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include "check.h"
#include "cfg.h"

namespace fs = std::filesystem;
static std::string slurp(const std::string& p) { std::ifstream f(p);  std::stringstream ss;  ss << f.rdbuf();  return ss.str(); }
static void spit(const std::string& p, const std::string& t) { std::ofstream f(p);  f << t; }
static int run(const std::string& args) { return std::system((std::string(SHOW_MAG_TOOL) + " " + args + " > /tmp/test_show_mag_out.txt 2>&1").c_str()); }
struct Result { double raw_rms = -1, raw_worst = -1, cal_rms = -1, cal_worst = -1;  long readings = 0; };
static Result result() {
    Result r;  const std::string out = slurp("/tmp/test_show_mag_out.txt");
    const size_t at = out.find("RESULT ");
    if (at != std::string::npos) std::sscanf(out.c_str() + at, "RESULT raw_rms_deg=%lf raw_worst_deg=%lf cal_rms_deg=%lf cal_worst_deg=%lf readings=%ld", &r.raw_rms, &r.raw_worst, &r.cal_rms, &r.cal_worst, &r.readings);
    return r;
}
static std::string set_value(std::string text, const std::string& key, const std::string& value) {
    const size_t at = text.find("\n" + key + " ");
    if (at == std::string::npos) throw std::runtime_error("test bug: key not in file: " + key);
    const size_t eq = text.find('=', at), end = text.find('\n', at + 1);
    return text.substr(0, eq + 1) + " " + value + text.substr(end);
}

int main() {
    std::puts("show_mag (the compass display tool)");
    const std::string T = "/tmp/test_show_mag_dir";
    fs::remove_all(T);  fs::create_directories(T);
    const std::string V = T + "/vehicle.cfg", S = T + "/sim.cfg";
    // Known files whatever your real numbers are: your files copied, then the compass numbers set by the test itself.
    struct Setup { const char* noise = "0"; const char* hx = "0"; const char* hy = "0"; const char* hz = "0"; const char* decl = "0";
                   const char* rate = "100"; const char* offx = "0"; const char* mount_yaw = "0"; };
    auto make = [&](const Setup& s) {
        std::string v = slurp(CFG_PATH);
        v = set_value(v, "mag.rate_hz", s.rate);  v = set_value(v, "mag.offset_x_ut", s.offx);  v = set_value(v, "mag.mount_yaw_deg", s.mount_yaw);
        spit(V, v);
        std::string c = slurp(SIM_SENSORS_PATH);
        c = set_value(c, "mag.noise_ut", s.noise);  c = set_value(c, "mag.hard_iron_x_ut", s.hx);  c = set_value(c, "mag.hard_iron_y_ut", s.hy);
        c = set_value(c, "mag.hard_iron_z_ut", s.hz);  c = set_value(c, "mag.declination_deg", s.decl);
        spit(S, c);
    };
    const std::string sel = " --vehicle " + V + " --sim " + S;
    const double H = Cfg(SIM_SENSORS_PATH).num("mag.horizontal_ut");

    { // your real files: it runs and changes nothing
        const std::string v0 = slurp(CFG_PATH), s0 = slurp(SIM_SENSORS_PATH);
        const int code = run(std::string("--vehicle ") + CFG_PATH + " --sim " + SIM_SENSORS_PATH);
        const std::string out = slurp("/tmp/test_show_mag_out.txt");
        CHECK(code == 0 && out.find("what your compass numbers do") != std::string::npos && out.find("What to read from this") != std::string::npos, "it runs on your real files and prints the table, the chart and the summary");
        CHECK(slurp(CFG_PATH) == v0 && slurp(SIM_SENSORS_PATH) == s0, "it does not change your files");
    }
    { Setup s;  make(s);  const int code = run(sel);  Result r = result();
      std::printf("        (perfect chip: worst error %.2e deg)\n", r.raw_worst);
      CHECK(code == 0 && r.raw_worst < 0.01 && r.cal_worst < 0.01, "a perfect chip with no metal on the drone gives the true heading all the way round"); }
    { Setup s;  s.hx = "3";  make(s);  run(sel);  Result r = result();
      const double expect = std::asin(3.0 / H) * 180 / 3.14159265358979;
      std::printf("        (metal field 3 uT: expected worst %.3f deg, measured %.3f deg without calibration, %.2e with)\n", expect, r.raw_worst, r.cal_worst);
      CHECK(std::fabs(r.raw_worst - expect) < 0.05 && r.cal_worst < 0.01, "a 3 uT metal field moves the heading by asin(3 / field) at worst; a perfect calibration removes it"); }
    { Setup s;  s.hx = "3";  s.offx = "3";  make(s);  run(sel);  Result r = result();
      CHECK(r.raw_worst < 0.01, "when vehicle.cfg already holds the right offset (3 uT), the 'without calibration' line is clean too"); }
    { Setup s;  s.noise = "0.6";  make(s);  run(sel);  Result r = result();
      const double expect = std::atan2(0.6, H) * 180 / 3.14159265358979;
      std::printf("        (noise 0.6 uT: expected %.3f deg, measured %.3f deg)\n", expect, r.cal_rms);
      CHECK(std::fabs(r.cal_rms - expect) < 0.3 * expect, "noise of 0.6 uT gives a heading error of about atan(0.6 / field) (within 30 %)"); }
    { Setup s;  s.decl = "10";  make(s);  run(sel);  Result r = result();
      CHECK(r.raw_worst < 0.01, "the heading is measured from magnetic north: a declination of 10 deg does not show as an error"); }
    { Setup s;  s.mount_yaw = "90";  make(s);  run(sel);  Result r = result();
      CHECK(r.raw_worst < 0.01, "a compass chip turned 90 deg on the frame (mount_yaw) still gives the true heading"); }
    { Setup s;  make(s);  run(sel + " --roll 20 --pitch -15");  Result r = result();
      CHECK(r.raw_worst < 0.01, "when the drone is tilted (roll 20, pitch -15) the heading is still right, because the reader levels the field first"); }
    { Setup s;  s.rate = "50";  make(s);  run(sel);  Result r = result();
      CHECK(r.readings >= 990 && r.readings <= 1000, "the chip rate comes from vehicle.cfg: 50 readings/s gives about 1000 readings in 20 s"); }
    { Setup s;  s.noise = "0.3";  s.hx = "2";  make(s);
      const int code = run(sel + " --csv " + T + "/o.csv");  Result r = result();
      const std::string csv = slurp(T + "/o.csv");
      long lines = 0;  for (char ch : csv) if (ch == '\n') ++lines;
      CHECK(code == 0 && lines == r.readings + 1 && csv.rfind("time_s,true_heading_deg,error_without_calibration_deg,error_with_calibration_deg", 0) == 0, "the CSV has a header and one row per reading");
      run(sel + " --seed 5 --csv " + T + "/a.csv");  run(sel + " --seed 5 --csv " + T + "/b.csv");  run(sel + " --seed 6 --csv " + T + "/c.csv");
      CHECK(slurp(T + "/a.csv") == slurp(T + "/b.csv") && slurp(T + "/a.csv") != slurp(T + "/c.csv"), "the same seed gives identical readings, another seed gives other noise"); }
    { Setup s;  s.noise = "-1";  make(s);  const int code = run(sel);
      CHECK(code != 0 && slurp("/tmp/test_show_mag_out.txt").find("ERROR") != std::string::npos, "negative noise in the file is refused with an ERROR line"); }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
