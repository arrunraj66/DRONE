// instruments.h: the drawing helpers and small tools of the ground station (moved out of gcs.cpp in piece M1, unchanged):
// the artificial horizon, the compass and height tapes, the climb bar, the plot-scale helper, the plain-words tables, the plan point and the history.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
#include "geo.h"
#include "mav_gcs.h"
#include "plots.h"

namespace {
const float PI_F = 3.14159265f;
ImVec2 operator+(ImVec2 a, ImVec2 b) { return ImVec2(a.x + b.x, a.y + b.y); }

// ---- the artificial horizon: sky above, ground below, tilted by the roll and shifted by the pitch ----
void horizon(ImDrawList* dl, ImVec2 p0, ImVec2 size, float roll, float pitch) {
    const ImVec2 c(p0.x + size.x / 2, p0.y + size.y / 2);
    const float k = size.y / (50.0f * PI_F / 180.0f);                    // pixels per radian: the window shows about 50 degrees of pitch
    const float off = pitch * k;                                          // nose up: the horizon moves DOWN the screen
    const float ca = std::cos(-roll), sa = std::sin(-roll);               // roll right: the world turns the other way
    auto R = [&](float x, float y) { return ImVec2(c.x + x * ca - y * sa, c.y + x * sa + y * ca); };
    const float L = size.x + size.y;
    dl->PushClipRect(p0, p0 + size, true);
    dl->AddRectFilled(p0, p0 + size, IM_COL32(30, 30, 34, 255));
    dl->AddQuadFilled(R(-L, -L + off), R(L, -L + off), R(L, off), R(-L, off), IM_COL32(52, 112, 190, 255));        // sky
    dl->AddQuadFilled(R(-L, off), R(L, off), R(L, L + off), R(-L, L + off), IM_COL32(120, 82, 48, 255));           // ground
    dl->AddLine(R(-L, off), R(L, off), IM_COL32(240, 240, 240, 255), 2.0f);
    for (int deg = -30; deg <= 30; deg += 10) {                           // the pitch ladder
        if (deg == 0) continue;
        const float y = off - deg * (PI_F / 180.0f) * k, w = (deg % 20 == 0) ? 46.0f : 26.0f;
        dl->AddLine(R(-w, y), R(w, y), IM_COL32(240, 240, 240, 200), 1.5f);
        char t[8];  std::snprintf(t, sizeof t, "%d", std::abs(deg));
        dl->AddText(R(w + 6, y - 8), IM_COL32(240, 240, 240, 200), t);
    }
    dl->PopClipRect();
    const ImU32 yel = IM_COL32(255, 200, 40, 255);                        // the drone itself, fixed in the middle
    dl->AddLine(ImVec2(c.x - 70, c.y), ImVec2(c.x - 24, c.y), yel, 3.5f);
    dl->AddLine(ImVec2(c.x + 24, c.y), ImVec2(c.x + 70, c.y), yel, 3.5f);
    dl->AddLine(ImVec2(c.x - 24, c.y), ImVec2(c.x - 24, c.y + 10), yel, 3.5f);
    dl->AddLine(ImVec2(c.x + 24, c.y), ImVec2(c.x + 24, c.y + 10), yel, 3.5f);
    dl->AddCircleFilled(c, 4, yel);
    dl->AddRect(p0, p0 + size, IM_COL32(70, 76, 90, 255), 4.0f);
}

// ---- the heading tape: a strip of compass that slides past a fixed pointer ----
void compass_tape(ImDrawList* dl, ImVec2 p0, ImVec2 size, float heading_deg) {
    dl->AddRectFilled(p0, p0 + size, IM_COL32(24, 26, 32, 255), 4.0f);
    dl->PushClipRect(p0, p0 + size, true);
    const float px = size.x / 90.0f;                                      // 90 degrees across
    const int first = (int)std::floor((heading_deg - 50) / 5) * 5;
    for (int d = first; d <= heading_deg + 50; d += 5) {
        const float x = p0.x + size.x / 2 + (d - heading_deg) * px;
        const int dd = ((d % 360) + 360) % 360;
        const bool big = dd % 15 == 0, numbered = dd % 30 == 0;
        dl->AddLine(ImVec2(x, p0.y + size.y - (big ? 14.f : 7.f)), ImVec2(x, p0.y + size.y), IM_COL32(200, 205, 215, 255));
        if (numbered) {
            const char* name = dd == 0 ? "N" : dd == 90 ? "E" : dd == 180 ? "S" : dd == 270 ? "W" : nullptr;
            char t[8];  std::snprintf(t, sizeof t, "%d", dd / 10);
            const char* s = name ? name : t;
            dl->AddText(ImVec2(x - ImGui::CalcTextSize(s).x / 2, p0.y + 2), name ? IM_COL32(255, 200, 40, 255) : IM_COL32(200, 205, 215, 255), s);
        }
    }
    dl->PopClipRect();
    const float cx = p0.x + size.x / 2;
    dl->AddTriangleFilled(ImVec2(cx - 6, p0.y), ImVec2(cx + 6, p0.y), ImVec2(cx, p0.y + 9), IM_COL32(255, 200, 40, 255));
    dl->AddRect(p0, p0 + size, IM_COL32(70, 76, 90, 255), 4.0f);
}

// ---- a vertical tape: numbers slide past a fixed pointer. Used for height. ----
void value_tape(ImDrawList* dl, ImVec2 p0, ImVec2 size, float value, float span, float step, const char* unit) {
    dl->AddRectFilled(p0, p0 + size, IM_COL32(24, 26, 32, 255), 4.0f);
    dl->PushClipRect(p0, p0 + size, true);
    const float px = size.y / span;
    const int i0 = (int)std::floor((value - span / 2) / step), i1 = (int)std::ceil((value + span / 2) / step);
    for (int i = i0; i <= i1; ++i) {
        const float v = i * step, y = p0.y + size.y / 2 - (v - value) * px;
        const bool whole = std::fabs(v - std::round(v)) < 1e-4;
        dl->AddLine(ImVec2(p0.x + size.x - (whole ? 14.f : 7.f), y), ImVec2(p0.x + size.x, y), IM_COL32(200, 205, 215, 255));
        if (whole) { char t[16];  std::snprintf(t, sizeof t, "%.0f", v);  dl->AddText(ImVec2(p0.x + 6, y - 8), IM_COL32(200, 205, 215, 255), t); }
    }
    dl->PopClipRect();
    const float y = p0.y + size.y / 2;
    char t[24];  std::snprintf(t, sizeof t, "%.2f %s", value, unit);
    const ImVec2 ts = ImGui::CalcTextSize(t);
    dl->AddRectFilled(ImVec2(p0.x, y - ts.y / 2 - 3), ImVec2(p0.x + size.x, y + ts.y / 2 + 3), IM_COL32(20, 90, 200, 255), 3.0f);
    dl->AddText(ImVec2(p0.x + (size.x - ts.x) / 2, y - ts.y / 2), IM_COL32(255, 255, 255, 255), t);
    dl->AddRect(p0, p0 + size, IM_COL32(70, 76, 90, 255), 4.0f);
}

// ---- a bar that fills up or down from the middle (climb rate) ----
void centre_bar(ImDrawList* dl, ImVec2 p0, ImVec2 size, float value, float range, ImU32 colour) {
    dl->AddRectFilled(p0, p0 + size, IM_COL32(24, 26, 32, 255), 4.0f);
    const float mid = p0.y + size.y / 2, h = std::clamp(value / range, -1.0f, 1.0f) * size.y / 2;
    dl->AddRectFilled(ImVec2(p0.x + 4, std::min(mid, mid - h)), ImVec2(p0.x + size.x - 4, std::max(mid, mid - h)), colour);
    dl->AddLine(ImVec2(p0.x, mid), ImVec2(p0.x + size.x, mid), IM_COL32(200, 205, 215, 255));
    dl->AddRect(p0, p0 + size, IM_COL32(70, 76, 90, 255), 4.0f);
}

// y limits that fit the last 30 s of two series, never narrower than `min_span` (a flat line must not blow the scale up)
void fit_y(const std::vector<float>& t, double t0, const std::vector<float>& a, const std::vector<float>& b, double min_span, double& lo, double& hi) {
    lo = 1e30;  hi = -1e30;
    for (size_t i = 0; i < t.size(); ++i) if (t[i] >= t0) { lo = std::min({lo, (double)a[i], (double)b[i]});  hi = std::max({hi, (double)a[i], (double)b[i]}); }
    if (lo > hi) { lo = -1;  hi = 1; }
    const double mid = (lo + hi) / 2, span = std::max(min_span, (hi - lo) * 1.2);
    lo = mid - span / 2;  hi = mid + span / 2;
}

const char* ack_words(int r) {
    switch (r) { case 0: return "accepted";  case 1: return "not now";  case 2: return "refused";  case 3: return "not supported";  case 4: return "failed"; }
    return "no answer";
}
const char* command_words(int c) {
    switch (c) { case 400: return "arm / disarm";  case 22: return "take off";  case 21: return "land";  case 245: return "save numbers";  case 17: return "hold position";  case 192: return "fly to a spot";  case 300: return "start mission";
                  case 20: return "return home";  case 179: return "set home";  case 211: return "release load"; }
    return "command";
}

// metres north and east of the drone's own (0, 0), from a latitude and longitude
void to_map(const VehicleState& s, double lat, double lon, double& north, double& east) {
    geo::Origin o;  o.lat_deg = s.home_lat_deg;  o.lon_deg = s.home_lon_deg;  o.alt_m = s.home_alt_m;
    const Vec3 v = geo::to_local(lat, lon, o.alt_m, o);  north = v.x;  east = v.y;
}

const char* mission_words(int r) {                 // MAV_MISSION_RESULT, in plain words
    switch (r) {
        case 0: return "stored on the drone";   case -2: return "no answer from the drone";   case 2: return "refused: frame";
        case 3: return "refused: item not supported";  case 4: return "refused: too many items";
        case 5: return "refused: a landing must be last";  case 6: return "refused: wait time";
        case 10: case 11: return "refused: place";  case 12: return "refused: height (0.5 to 100 m)";
        case 13: return "refused: out of order";  case 14: return "refused: a mission is running";  case 15: return "cancelled";
    }
    return "refused";
}

struct PlanPoint { float n = 0, e = 0, h = 6, hold = 0; };      // a planned waypoint, metres north / east of the drone's start

struct History {                                  // the last minute, for the graphs and the map
    std::vector<float> t, roll, pitch, alt, climb, pn, pe, speed, volts, amps;
    void add(float now, const VehicleState& s) {
        double n = 0, e = 0;  if (s.have_home) to_map(s, s.lat_deg, s.lon_deg, n, e);
        t.push_back(now);  roll.push_back(s.roll * 180 / PI_F);  pitch.push_back(s.pitch * 180 / PI_F);
        alt.push_back(s.rel_alt_m);  climb.push_back(-s.vd);  pn.push_back((float)n);  pe.push_back((float)e);
        speed.push_back(std::sqrt(s.vn * s.vn + s.ve * s.ve));  volts.push_back(s.volts);  amps.push_back(s.amps);
        while (t.size() > 1 && now - t.front() > 60) for (std::vector<float>* v : {&t, &roll, &pitch, &alt, &climb, &pn, &pe, &speed, &volts, &amps}) v->erase(v->begin());
    }
};
}  // namespace
