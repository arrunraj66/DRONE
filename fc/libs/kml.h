// kml.h: write a flown track or a plan as a .kml file, which Google Earth and most map programs open.
// Plain text in, plain text out: no window, no files here (save() is the only one that writes).
#pragma once
#include <cstdio>
#include <fstream>
#include <string>
#include "geo.h"
#include "plan.h"
#include "tlog.h"

namespace kml {

inline std::string escape(const std::string& s) {
    std::string o;
    for (char c : s) { if (c == '&') o += "&amp;";  else if (c == '<') o += "&lt;";  else if (c == '>') o += "&gt;";  else o += c; }
    return o;
}
// KML wants longitude FIRST, then latitude, then height
inline std::string coord(double lat, double lon, double h) { char b[96];  std::snprintf(b, sizeof b, "%.7f,%.7f,%.2f ", lon, lat, h);  return b; }
inline std::string head(const std::string& name) {
    return "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n<Document>\n<name>" + escape(name) + "</name>\n"
           "<Style id=\"track\"><LineStyle><color>ff00d7ff</color><width>3</width></LineStyle><PolyStyle><color>4000d7ff</color></PolyStyle></Style>\n"
           "<Style id=\"fence\"><LineStyle><color>ff4040ff</color><width>2</width></LineStyle><PolyStyle><color>204040ff</color></PolyStyle></Style>\n";
}
inline std::string tail() { return "</Document>\n</kml>\n"; }
inline std::string point(const std::string& name, double lat, double lon, double h) {
    return "<Placemark><name>" + escape(name) + "</name><Point><altitudeMode>relativeToGround</altitudeMode><coordinates>" + coord(lat, lon, h) + "</coordinates></Point></Placemark>\n";
}
inline std::string line(const std::string& name, const std::string& coords, const char* style, bool curtain) {
    return "<Placemark><name>" + escape(name) + "</name><styleUrl>#" + style + "</styleUrl><LineString>" + (curtain ? "<extrude>1</extrude>" : "") +
           "<altitudeMode>relativeToGround</altitudeMode><coordinates>" + coords + "</coordinates></LineString></Placemark>\n";
}

// rows without a position (no GPS yet) are left out. points: how many rows were written
inline std::string track(const tlog::Log& log, const std::string& name, size_t* points = nullptr) {
    std::string coords;  size_t n = 0;
    const tlog::Sample* first = nullptr;  const tlog::Sample* last = nullptr;  const tlog::Sample* top = nullptr;
    for (const tlog::Sample& s : log.rows) {
        if (s.lat_deg == 0 && s.lon_deg == 0) continue;
        coords += coord(s.lat_deg, s.lon_deg, s.height_m);  ++n;
        if (!first) first = &s;
        last = &s;
        if (!top || s.height_m > top->height_m) top = &s;
    }
    if (points) *points = n;
    std::string o = head(name);
    if (n) {
        o += line("flight", coords, "track", true);
        o += point("start", first->lat_deg, first->lon_deg, first->height_m);
        o += point("end", last->lat_deg, last->lon_deg, last->height_m);
        char b[48];  std::snprintf(b, sizeof b, "highest %.1f m", top->height_m);
        o += point(b, top->lat_deg, top->lon_deg, top->height_m);
    }
    return o + tail();
}

inline std::string mission(const plan::Plan& p, const geo::Origin& at, const std::string& name) {
    double npd, epd;  geo::metres_per_degree(at.lat_deg, npd, epd);
    auto lat = [&](double n) { return at.lat_deg + n / npd; };
    auto lon = [&](double e) { return at.lon_deg + e / epd; };
    std::string o = head(name), coords;
    o += point("home", at.lat_deg, at.lon_deg, 0);
    for (size_t i = 0; i < p.pts.size(); ++i) {
        const plan::Point& q = p.pts[i];
        coords += coord(lat(q.n), lon(q.e), q.h);
        o += point("WP" + std::to_string(i + 1), lat(q.n), lon(q.e), q.h);
    }
    if (p.pts.size() > 1) o += line("route", coords, "track", false);
    auto ring = [&](const std::string& title, const std::vector<float>& n, const std::vector<float>& e) {
        if (n.size() < 3) return;
        std::string c;
        for (size_t i = 0; i <= n.size(); ++i) c += coord(lat(n[i % n.size()]), lon(e[i % n.size()]), p.fence.max_height);
        o += line(title, c, "fence", true);
    };
    ring("fence", p.fence.poly_n, p.fence.poly_e);
    for (size_t i = 0; i < p.fence.nogo.size(); ++i) ring("no-go " + std::to_string(i + 1), p.fence.nogo[i].n, p.fence.nogo[i].e);
    for (size_t i = 0; i < p.rally.size(); ++i) o += point("rally " + std::to_string(i + 1), lat(p.rally[i].n), lon(p.rally[i].e), 0);
    return o + tail();
}

inline bool save(const std::string& path, const std::string& text) {
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    f << text;
    return (bool)f;
}

}  // namespace kml
