// test_tlog: flight logs (piece M8): write, read back, bad lines, statistics, the folder list. Uses a temporary folder. No window, no link.
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include "check.h"
#include "tlog.h"

using namespace tlog;
static tlog::Sample smp(double h, double roll) { Sample s;  s.height_m = h;  s.roll_deg = roll;  s.lat_deg = 12.9715987;  s.lon_deg = 77.5945627;  s.volts = 15.2;  s.batt_pct = 80;  s.armed = 1;  return s; }

int main() {
    const std::string dir = (std::filesystem::temp_directory_path() / "quadfc_tlog_test").string();
    std::filesystem::remove_all(dir);
    std::printf("-- one line\n");
    Sample a = smp(12.3456, -1.5);  a.t = 4.2;
    Sample b;
    CHECK(parse_line(line(a), b) && std::fabs(b.t - 4.2) < 1e-9 && std::fabs(b.height_m - 12.3456) < 1e-9 && std::fabs(b.roll_deg + 1.5) < 1e-9, "a line written can be read back");
    CHECK(std::fabs(b.lat_deg - 12.9715987) < 1e-9 && std::fabs(b.lon_deg - 77.5945627) < 1e-9, "latitude and longitude keep 7 decimals (about 1 cm)");
    CHECK(!parse_line("1,2,3", b) && !parse_line(line(a) + ",9", b) && !parse_line("", b) && !parse_line(std::string("x") + line(a), b), "too few, too many, empty, or not numbers: refused");
    CHECK(header().find("time_s,roll_deg") == 0 && header().find("armed") != std::string::npos, "the header names the columns");
    std::printf("-- recording\n");
    Recorder rec;
    CHECK(rec.start(dir + "/sub/flight_a.csv", 100.0, 0.1) && rec.recording(), "starts, and creates the folder if it is missing");
    int written = 0;
    for (int k = 0; k < 100; ++k) written += rec.add(100.0 + k * 0.01, smp(k * 0.1, 0.0)) ? 1 : 0;      // 100 readings in 1 s
    CHECK(written == 10 && rec.rows() == 10, "readings come faster than 10 per second: only 10 are kept");
    rec.stop();
    CHECK(!rec.recording() && !rec.add(200.0, smp(0, 0)), "after stop nothing more is written");
    Log lg = load(dir + "/sub/flight_a.csv");
    CHECK(lg.ok && lg.rows.size() == 10 && lg.bad_lines == 0, "the file reads back with 10 rows and no bad lines");
    CHECK(std::fabs(lg.rows.front().t) < 1e-9 && std::fabs(lg.duration() - 0.9) < 0.02, "time counts from the start of the recording: 0 to 0.9 s");
    CHECK(std::fabs(lg.rows[3].height_m - 3.0) < 1e-3, "the numbers are the ones that were written (row 3 = height 3.0)");
    CHECK(!rec.start(dir + "/sub/flight_a.csv/x/y.csv", 0.0) && !rec.recording(), "a path that cannot be made (a folder inside a file) fails cleanly");
    std::printf("-- damaged files\n");
    {   std::ofstream f(dir + "/bad.csv");  f << header() << "\n" << line(a) << "\nnot,a,line\n" << line(a) << "\n\n";  }
    lg = load(dir + "/bad.csv");
    CHECK(lg.ok && lg.rows.size() == 2 && lg.bad_lines == 1, "a damaged line in the middle is skipped and counted, the rest is kept");
    {   std::ofstream f(dir + "/other.csv");  f << "a,b,c\n1,2,3\n";  }
    lg = load(dir + "/other.csv");
    CHECK(!lg.ok && lg.rows.empty() && lg.error.find("not a log") != std::string::npos, "a csv from something else is refused with a reason");
    {   std::ofstream f(dir + "/empty.csv");  }
    CHECK(!load(dir + "/empty.csv").ok && !load(dir + "/nothing_here.csv").ok && load(dir + "/nothing_here.csv").error.find("cannot open") != std::string::npos, "an empty or missing file is refused");
    {   std::ofstream f(dir + "/win.csv", std::ios::binary);  f << header() << "\r\n" << line(a) << "\r\n";  }
    CHECK(load(dir + "/win.csv").rows.size() == 1, "Windows line endings (CR LF) are fine");
    std::printf("-- statistics and the folder\n");
    std::vector<double> v = {3, -1, 4, 1, 5};
    Stats st = stats(v);
    CHECK(st.n == 5 && st.lo == -1 && st.hi == 5 && std::fabs(st.mean - 2.4) < 1e-12, "min, max and mean of five numbers");
    CHECK(stats({}).n == 0, "no numbers: no crash");
    {   std::ofstream f(dir + "/flight_20261222_100000.csv");  f << header() << "\n";  std::ofstream g(dir + "/flight_20261222_120000.csv");  g << header() << "\n";  std::ofstream h(dir + "/notes.txt");  h << "x";  }
    const auto names = list_logs(dir);
    CHECK(names.size() >= 2 && names[0] > names[1] && std::find(names.begin(), names.end(), std::string("notes.txt")) == names.end(), "the list holds only .csv files, newest name first");
    CHECK(list_logs(dir + "/no_such_folder").empty(), "a missing folder gives an empty list");
    std::filesystem::remove_all(dir);
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
