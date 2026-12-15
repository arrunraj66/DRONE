#include <algorithm>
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
static int run(const std::string& args) { return std::system((std::string(SHOW_IMU_TOOL) + " " + args + " > /tmp/test_show_imu_out.txt 2>&1").c_str()); }
struct Result { double gyro_std = -1, accel_std = -1, gx = 0, gy = 0, gz = 0, ax = 0, ay = 0, az = 0, drift = -1, tilt = -1;  long samples = 0; };
static Result result() {
    Result r;  const std::string out = slurp("/tmp/test_show_imu_out.txt");
    const size_t at = out.find("RESULT ");
    if (at != std::string::npos)
        std::sscanf(out.c_str() + at, "RESULT gyro_std=%lf accel_std=%lf gyro_mean_x=%lf gyro_mean_y=%lf gyro_mean_z=%lf accel_mean_x=%lf accel_mean_y=%lf accel_mean_z=%lf drift_deg=%lf tilt_deg=%lf samples=%ld",
                    &r.gyro_std, &r.accel_std, &r.gx, &r.gy, &r.gz, &r.ax, &r.ay, &r.az, &r.drift, &r.tilt, &r.samples);
    return r;
}
static std::string set_value(std::string text, const std::string& key, const std::string& value) {
    const size_t at = text.find("\n" + key + " ");
    if (at == std::string::npos) throw std::runtime_error("test bug: key not in file: " + key);
    const size_t eq = text.find('=', at), end = text.find('\n', at + 1);
    return text.substr(0, eq + 1) + " " + value + text.substr(end);
}

int main() {
    std::puts("show_imu (the IMU display tool)");
    const std::string T = "/tmp/test_show_imu_dir";
    fs::remove_all(T);  fs::create_directories(T);
    const std::string V = T + "/vehicle.cfg", S = T + "/sim.cfg";
    // Known files whatever your real numbers are: your files copied, then the IMU numbers set by the test itself.
    struct Setup { const char* gn = "0"; const char* an = "0"; const char* gb = "0"; const char* ab = "0"; const char* loop = "400"; };
    auto make = [&](const Setup& s) {
        spit(V, set_value(slurp(CFG_PATH), "loop.rate_hz", s.loop));
        std::string c = slurp(SIM_SENSORS_PATH);
        c = set_value(c, "imu.gyro_noise_rads", s.gn);  c = set_value(c, "imu.accel_noise_ms2", s.an);
        c = set_value(c, "imu.gyro_bias_sigma_rads", s.gb);  c = set_value(c, "imu.accel_bias_sigma_ms2", s.ab);
        spit(S, c);
    };
    const std::string sel = " --vehicle " + V + " --sim " + S;
    const double R2D = 180.0 / 3.14159265358979, G = 9.80665;

    { // your real files: it runs and changes nothing
        const std::string v0 = slurp(CFG_PATH), s0 = slurp(SIM_SENSORS_PATH);
        const int code = run(std::string("--vehicle ") + CFG_PATH + " --sim " + SIM_SENSORS_PATH);
        const std::string out = slurp("/tmp/test_show_imu_out.txt");
        CHECK(code == 0 && out.find("what your IMU numbers do") != std::string::npos && out.find("What to read from this") != std::string::npos, "it runs on your real files and prints the table and the summary");
        CHECK(slurp(CFG_PATH) == v0 && slurp(SIM_SENSORS_PATH) == s0, "it does not change your files");
    }
    { Setup s;  make(s);  const int code = run(sel);  Result r = result();
      std::printf("        (perfect chip: drift %.2e deg, tilt %.2e deg, accel z %.5f)\n", r.drift, r.tilt, r.az);
      CHECK(code == 0 && r.gyro_std == 0 && r.accel_std == 0 && r.drift < 1e-9 && r.tilt < 1e-9 && std::fabs(r.az + G) < 1e-9,
            "a perfect chip reads exactly 0 on the gyro and exactly gravity on the accelerometer, with no drift and no tilt"); }
    { Setup s;  s.gn = "0.01";  s.an = "0.2";  make(s);  run(sel);  Result r = result();
      std::printf("        (noise 0.01 rad/s and 0.2 m/s2 asked for; measured %.5f and %.4f over %ld samples)\n", r.gyro_std, r.accel_std, r.samples);
      CHECK(std::fabs(r.gyro_std - 0.01) < 0.05 * 0.01 && std::fabs(r.accel_std - 0.2) < 0.05 * 0.2, "the noise measured over 4000 samples matches the noise in the file (within 5 %)");
      const double arw = 0.01 * std::sqrt(10.0 / 400) * R2D;
      CHECK(r.drift < 4 * arw, "with noise only, the drift after 10 s stays within 4 standard deviations of the random walk (sigma x sqrt(dt x time))"); }
    { Setup s;  s.gb = "0.01";  make(s);  run(sel);  Result r = result();
      const double biggest = std::max({std::fabs(r.gx), std::fabs(r.gy), std::fabs(r.gz)});
      std::printf("        (gyro offset spread 0.01 rad/s: this run picked %.5f, %.5f, %.5f; drift %.3f deg in 10 s)\n", r.gx, r.gy, r.gz, r.drift);
      CHECK(biggest > 0 && std::fabs(r.drift - biggest * 10 * R2D) < 0.01 * r.drift, "with an offset only, the drift is the biggest offset times 10 s (an offset of 0.01 rad/s gives 5.7 deg in 10 s)"); }
    { Setup s;  s.ab = "0.1";  make(s);  run(sel);  Result r = result();
      const double expect = std::atan2(std::hypot(r.ax, r.ay), -r.az) * R2D;
      CHECK(r.tilt > 0 && std::fabs(r.tilt - expect) < 0.001, "the accelerometer tilt error is atan(offset on x and y / gravity), worked out from the printed averages"); }
    { Setup s;  s.gn = "0.01";  s.gb = "0.01";  make(s);
      run(sel + " --seed 5 --csv " + T + "/a.csv");  Result a = result();
      run(sel + " --seed 5 --csv " + T + "/b.csv");  Result b = result();
      run(sel + " --seed 6 --csv " + T + "/c.csv");  Result c = result();
      CHECK(slurp(T + "/a.csv") == slurp(T + "/b.csv") && slurp(T + "/a.csv") != slurp(T + "/c.csv"), "the same seed gives identical readings, another seed gives other noise");
      CHECK(a.gx == b.gx && a.gx != c.gx, "the offset picked for the run changes with the seed");
      const std::string csv = slurp(T + "/a.csv");  long lines = 0;  for (char ch : csv) if (ch == '\n') ++lines;
      CHECK(lines == a.samples + 1 && csv.rfind("time_s,gyro_x_rads,gyro_y_rads,gyro_z_rads,accel_x_ms2,accel_y_ms2,accel_z_ms2", 0) == 0, "the CSV has a header and one row per sample"); }
    { Setup s;  s.loop = "200";  make(s);  run(sel);  Result r = result();
      CHECK(r.samples == 2000, "the sample rate comes from loop.rate_hz in vehicle.cfg: 200 Hz gives 2000 samples in 10 s"); }
    { Setup s;  s.gn = "-1";  make(s);  const int code = run(sel);
      CHECK(code != 0 && slurp("/tmp/test_show_imu_out.txt").find("ERROR") != std::string::npos, "negative noise in the file is refused with an ERROR line"); }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
