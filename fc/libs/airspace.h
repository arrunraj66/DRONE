// airspace.h: airports and the distance bands around them (piece M6d). India's drone rules count distance from the airport PERIMETER:
//   inside 5 km  : shown here as a no-flight area (check the Digital Sky map for the exact red zone)
//   5 - 8 km     : yellow at every height (air traffic permission needed)
//   8 - 12 km    : green up to 200 ft (60 m), yellow above that
//   beyond 12 km : the airport adds nothing
// You type the airports in config/airports.cfg:   airport <lat> <lon> <metres from that point to the airport edge> <name>
// This is a reminder for planning, NOT the legal map: always check the Digital Sky airspace map before flying. Ground-station code only.
#pragma once
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace airspace {

constexpr double RED_M = 5000, YELLOW_M = 8000, LIMITED_M = 12000;     // metres from the airport perimeter
constexpr double LIMITED_HEIGHT_M = 60;                                 // 200 ft: above this the 8-12 km band needs permission

struct Airport { std::string name;  double lat = 0, lon = 0, perimeter_m = 0; };

// metres between two places (haversine)
inline double distance_m(double lat1, double lon1, double lat2, double lon2) {
    const double r = 6371000.0, d2r = 3.14159265358979323846 / 180.0;
    const double a = std::sin((lat2 - lat1) * d2r / 2), b = std::sin((lon2 - lon1) * d2r / 2);
    const double h = a * a + std::cos(lat1 * d2r) * std::cos(lat2 * d2r) * b * b;
    return 2 * r * std::asin(std::min(1.0, std::sqrt(h)));
}

// 0 = inside 5 km of the perimeter, 1 = 5-8 km, 2 = 8-12 km, 3 = beyond
inline int band_of(const Airport& a, double lat, double lon) {
    const double d = std::max(0.0, distance_m(a.lat, a.lon, lat, lon) - a.perimeter_m);
    return d < RED_M ? 0 : d < YELLOW_M ? 1 : d < LIMITED_M ? 2 : 3;
}

struct Parsed { bool ok = true;  std::string error;  std::vector<Airport> list; };

inline Parsed parse(const std::string& text) {
    Parsed r;  std::istringstream in(text);  std::string line;  int n = 0;
    while (std::getline(in, line)) {
        ++n;
        const size_t hash = line.find('#');  if (hash != std::string::npos) line.resize(hash);
        std::istringstream ls(line);  std::string word;
        if (!(ls >> word)) continue;
        if (word != "airport") { r.ok = false;  r.error = "line " + std::to_string(n) + ": unknown word '" + word + "' (only 'airport' is known)";  r.list.clear();  return r; }
        Airport a;
        if (!(ls >> a.lat >> a.lon >> a.perimeter_m) || a.lat < -90 || a.lat > 90 || a.lon < -180 || a.lon > 180 || a.perimeter_m < 0 || a.perimeter_m > 20000) {
            r.ok = false;  r.error = "line " + std::to_string(n) + ": needs  airport <lat> <lon> <metres to the airport edge, 0 to 20000> <name>";  r.list.clear();  return r;
        }
        std::getline(ls, a.name);
        const size_t b = a.name.find_first_not_of(" \t"), e = a.name.find_last_not_of(" \t\r");  a.name = b == std::string::npos ? "" : a.name.substr(b, e - b + 1);
        if (a.name.empty()) a.name = "airport " + std::to_string(r.list.size() + 1);
        r.list.push_back(a);
    }
    return r;
}

inline Parsed load(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { Parsed r;  r.ok = false;  r.error = "cannot open " + path;  return r; }
    std::stringstream ss;  ss << f.rdbuf();
    return parse(ss.str());
}

}  // namespace airspace
