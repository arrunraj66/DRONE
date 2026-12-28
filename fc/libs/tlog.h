// tlog.h: flight logs of the ground station (piece M8): a recorder that writes what the drone reported to a .csv file, and a reader that loads one
// back and gives the numbers for a graph. Plain text, one line per reading, so a spreadsheet opens it too. No window, no link: the page fills in a Sample.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace tlog {

struct Sample {
    double t = 0;                                  // seconds since the recording started
    double roll_deg = 0, pitch_deg = 0, yaw_deg = 0;
    double height_m = 0, climb_mps = 0, speed_mps = 0;
    double volts = 0, amps = 0, batt_pct = -1;
    double lat_deg = 0, lon_deg = 0;
    double armed = 0;                              // 1 or 0
};
constexpr int N_COLS = 13;
inline const char* col_name(int i) {
    static const char* n[N_COLS] = {"time_s", "roll_deg", "pitch_deg", "yaw_deg", "height_m", "climb_mps", "speed_mps", "volts", "amps", "battery_pct", "lat_deg", "lon_deg", "armed"};
    return i >= 0 && i < N_COLS ? n[i] : "";
}
inline double value(const Sample& s, int i) {
    switch (i) {
        case 0: return s.t;  case 1: return s.roll_deg;  case 2: return s.pitch_deg;  case 3: return s.yaw_deg;  case 4: return s.height_m;
        case 5: return s.climb_mps;  case 6: return s.speed_mps;  case 7: return s.volts;  case 8: return s.amps;  case 9: return s.batt_pct;
        case 10: return s.lat_deg;  case 11: return s.lon_deg;  default: return s.armed;
    }
}
inline std::string header() { std::string h;  for (int i = 0; i < N_COLS; ++i) { if (i) h += ",";  h += col_name(i); }  return h; }
inline std::string line(const Sample& s) {
    std::string out;  char b[40];
    for (int i = 0; i < N_COLS; ++i) {
        std::snprintf(b, sizeof b, i >= 10 && i <= 11 ? "%.7f" : "%.4f", value(s, i));
        if (i) out += ",";
        out += b;
    }
    return out;
}
// one line back into a Sample; false if it does not have exactly 13 numbers
inline bool parse_line(const std::string& text, Sample& out) {
    double v[N_COLS];  size_t pos = 0;
    for (int i = 0; i < N_COLS; ++i) {
        if (pos >= text.size()) return false;
        const char* start = text.c_str() + pos;  char* end = nullptr;
        v[i] = std::strtod(start, &end);
        if (end == start) return false;
        pos = (size_t)(end - text.c_str());
        if (i < N_COLS - 1) { if (pos >= text.size() || text[pos] != ',') return false;  ++pos; }
    }
    while (pos < text.size() && (text[pos] == '\r' || text[pos] == ' ')) ++pos;
    if (pos != text.size()) return false;
    out = Sample{v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12]};
    return true;
}

struct Log {
    std::vector<Sample> rows;
    int bad_lines = 0;                              // lines that were skipped
    bool ok = false;                                // the header was ours
    std::string error;
    std::vector<double> column(int c) const { std::vector<double> v;  v.reserve(rows.size());  for (const Sample& s : rows) v.push_back(value(s, c));  return v; }
    double duration() const { return rows.empty() ? 0.0 : rows.back().t - rows.front().t; }
};
inline Log parse(const std::string& text) {
    Log lg;  size_t p = 0;  bool first = true;
    while (p < text.size()) {
        size_t e = text.find('\n', p);  if (e == std::string::npos) e = text.size();
        std::string ln = text.substr(p, e - p);  p = e + 1;
        if (!ln.empty() && ln.back() == '\r') ln.pop_back();
        if (first) { first = false;  if (ln != header()) { lg.error = "not a log written by this program (the first line is different)";  return lg; }  lg.ok = true;  continue; }
        if (ln.empty()) continue;
        Sample s;  if (parse_line(ln, s)) lg.rows.push_back(s);  else ++lg.bad_lines;
    }
    if (first) lg.error = "the file is empty";
    return lg;
}
inline Log load(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { Log l;  l.error = "cannot open " + path;  return l; }
    std::string text((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    return parse(text);
}

struct Stats { double lo = 0, hi = 0, mean = 0;  size_t n = 0; };
inline Stats stats(const std::vector<double>& v) {
    Stats s;  s.n = v.size();  if (v.empty()) return s;
    s.lo = s.hi = v[0];  double sum = 0;
    for (double x : v) { s.lo = std::min(s.lo, x);  s.hi = std::max(s.hi, x);  sum += x; }
    s.mean = sum / (double)v.size();  return s;
}

// ---- comparing two flights (batch 3) ----
// when the drone left the ground: the first row that is armed and above half a metre. -1 = it never did
inline double takeoff_time(const Log& l) {
    for (const Sample& s : l.rows) if (s.armed > 0.5 && s.height_m > 0.5) return s.t;
    return -1;
}
// the value of one column at a time, by straight lines between the rows (held at the ends)
inline double at_time(const Log& l, int col, double t) {
    if (l.rows.empty()) return 0;
    auto it = std::lower_bound(l.rows.begin(), l.rows.end(), t, [](const Sample& s, double v) { return s.t < v; });
    if (it == l.rows.begin()) return value(*it, col);
    if (it == l.rows.end()) return value(l.rows.back(), col);
    const Sample& a = *(it - 1);  const Sample& b = *it;
    const double k = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0;
    return value(a, col) + k * (value(b, col) - value(a, col));
}
// how far apart two logs are in one column, over the time both cover. shift: b's time + shift = a's time
struct Diff { double rms = 0, worst = 0, seconds = 0;  size_t n = 0; };
inline Diff difference(const Log& a, const Log& b, int col, double shift) {
    Diff d;
    if (a.rows.empty() || b.rows.empty()) return d;
    const double from = std::max(a.rows.front().t, b.rows.front().t + shift), to = std::min(a.rows.back().t, b.rows.back().t + shift);
    double sum = 0, first = 0, last = 0;
    for (const Sample& s : a.rows) {
        if (s.t < from || s.t > to) continue;
        double e = value(s, col) - at_time(b, col, s.t - shift);
        if (col == 3) e = std::remainder(e, 360.0);                     // yaw: 359 and 1 degree are 2 apart
        sum += e * e;  d.worst = std::max(d.worst, std::fabs(e));
        if (!d.n) first = s.t;
        last = s.t;  ++d.n;
    }
    if (d.n) { d.rms = std::sqrt(sum / (double)d.n);  d.seconds = last - first; }
    return d;
}

// writes samples to a file, at most one every `min_period_s`
class Recorder {
public:
    bool start(const std::string& path, double now_s, double min_period_s = 0.1) {
        stop();
        std::error_code ec;  const std::filesystem::path pp(path);
        if (pp.has_parent_path()) std::filesystem::create_directories(pp.parent_path(), ec);
        out_.open(path, std::ios::trunc);
        if (!out_) return false;
        out_ << header() << "\n";  path_ = path;  t0_ = now_s;  period_ = min_period_s;  rows_ = 0;  last_t_ = -1e9;  return true;
    }
    // now_s: the clock of the caller; the time in the file counts from start()
    bool add(double now_s, Sample s) {
        if (!out_.is_open() || now_s - last_t_ < period_ - 1e-6) return false;     // (1e-6: so 100.1 - 100.0 counts as a tenth of a second)
        last_t_ = now_s;  s.t = now_s - t0_;
        out_ << line(s) << "\n";  ++rows_;  if (rows_ % 20 == 0) out_.flush();
        return true;
    }
    void stop() { if (out_.is_open()) out_.close(); }
    bool recording() const { return out_.is_open(); }
    long rows() const { return rows_; }
    const std::string& path() const { return path_; }
private:
    std::ofstream out_;  std::string path_;  double t0_ = 0, period_ = 0.1, last_t_ = -1e9;  long rows_ = 0;
};

// the .csv files in a folder, newest name first (the names carry the date, so that is newest in time too)
inline std::vector<std::string> list_logs(const std::string& dir) {
    std::vector<std::string> v;  std::error_code ec;
    for (const auto& e : std::filesystem::directory_iterator(dir, ec))
        if (e.is_regular_file(ec) && e.path().extension() == ".csv") v.push_back(e.path().filename().string());
    std::sort(v.begin(), v.end(), [](const std::string& a, const std::string& b) { return a > b; });
    return v;
}

}  // namespace tlog
