// gcs: our own ground station (piece 39). A window that listens to a MAVLink drone (sitl, the viewer, one day the real board),
// shows what it says, and sends it commands. Dear ImGui + ImPlot, the same look as the viewer's panels.
//   ./build/gcs                        listens on UDP 14550, talks to 127.0.0.1:14540
//   ./build/gcs --listen 14550 --to 192.168.1.20:14540
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <memory>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include "geo.h"
#include "mav_gcs.h"
#include "plots.h"
#include "serial_transport.h"
#include "udp_transport.h"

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
    switch (c) { case 400: return "arm / disarm";  case 22: return "take off";  case 21: return "land";  case 245: return "save numbers";  case 17: return "hold position";  case 192: return "fly to a spot";  case 300: return "start mission"; }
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
    std::vector<float> t, roll, pitch, alt, climb, pn, pe;
    void add(float now, const VehicleState& s) {
        double n = 0, e = 0;  if (s.have_home) to_map(s, s.lat_deg, s.lon_deg, n, e);
        t.push_back(now);  roll.push_back(s.roll * 180 / PI_F);  pitch.push_back(s.pitch * 180 / PI_F);
        alt.push_back(s.rel_alt_m);  climb.push_back(-s.vd);  pn.push_back((float)n);  pe.push_back((float)e);
        while (t.size() > 1 && now - t.front() > 60) { t.erase(t.begin());  roll.erase(roll.begin());  pitch.erase(pitch.begin());  alt.erase(alt.begin());  climb.erase(climb.begin());  pn.erase(pn.begin());  pe.erase(pe.begin()); }
    }
};
}  // namespace

int main(int argc, char** argv) {
    int listen_port = 14550, to_port = 14540, baud = 57600;  std::string to_host = "127.0.0.1", serial_dev;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--listen" && i + 1 < argc) listen_port = std::atoi(argv[++i]);
        else if (a == "--serial" && i + 1 < argc) serial_dev = argv[++i];      // e.g. /dev/ttyUSB0 (piece 44)
        else if (a == "--baud" && i + 1 < argc) baud = std::atoi(argv[++i]);
        else if (a == "--to" && i + 1 < argc) {
            const std::string t = argv[++i];  const auto c = t.find(':');
            to_host = t.substr(0, c);  if (c != std::string::npos) to_port = std::atoi(t.c_str() + c + 1);
        } else { std::fprintf(stderr, "unknown option %s\n", a.c_str());  return 2; }
    }
    std::unique_ptr<Transport> wire_owner;
    if (!serial_dev.empty()) {
        auto s = std::make_unique<SerialTransport>(serial_dev, baud);
        if (!s->ok()) return 1;                                             // the reason has been printed
        wire_owner = std::move(s);
    } else {
        auto u = std::make_unique<UdpTransport>(listen_port, to_host, to_port);
        if (!u->ok()) { std::fprintf(stderr, "cannot listen on UDP %d (is another ground station running?)\n", listen_port);  return 1; }
        wire_owner = std::move(u);
    }
    Transport& wire = *wire_owner;
    GcsLink link(wire);

    if (!glfwInit()) { std::fprintf(stderr, "cannot start GLFW\n");  return 1; }
    glfwWindowHint(GLFW_SAMPLES, 4);
    GLFWwindow* win = glfwCreateWindow(1600, 900, "drone ground station", nullptr, nullptr);
    if (!win) { std::fprintf(stderr, "cannot open window\n");  glfwTerminate();  return 1; }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    gui::init(win);  gui::plots_init();  gui::plots_theme();

    History hist;  double last_hist = 0, params_asked_at = -100;  bool was_ok = false;
    float takeoff_h = 5.0f;  bool force = false;  float goto_n = 20.0f, goto_e = 0.0f;
    std::vector<PlanPoint> plan;  bool land_end = false;  float plan_h = 6.0f;  long seen_download = 0;
    std::vector<std::string> shown_log;

    while (!glfwWindowShouldClose(win)) {
        glfwPollEvents();
        const double now = glfwGetTime();
        const uint64_t now_us = (uint64_t)(now * 1e6);
        link.poll(now_us);
        const bool ok = link.link_ok(now_us);
        const VehicleState& s = link.state();
        if (ok && !was_ok) { hist = History();  params_asked_at = -100; }                     // a fresh start of the picture
        was_ok = ok;
        if (ok && now - last_hist > 0.05) { hist.add((float)now, s);  last_hist = now; }
        // ask for the numbers when the link comes up, and again if the list is incomplete a few seconds later
        if (ok && (int)link.params().size() < std::max(1, link.params_expected()) && now - params_asked_at > 4.0) { link.request_params();  params_asked_at = now; }

        int w, h;  glfwGetFramebufferSize(win, &w, &h);
        glViewport(0, 0, w, h);  glClearColor(0.05f, 0.055f, 0.065f, 1);  glClear(GL_COLOR_BUFFER_BIT);
        gui::frame_begin();
        const ImVec2 D = ImGui::GetIO().DisplaySize;
        const ImGuiCond once = ImGuiCond_FirstUseEver;

        // ---------------- top bar ----------------
        ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_Always);  ImGui::SetNextWindowSize(ImVec2(D.x - 20, 0), ImGuiCond_Always);
        ImGui::Begin("##bar", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar);
        {
            const ImVec4 green(0.24f, 0.86f, 0.59f, 1), red(1.0f, 0.35f, 0.35f, 1), amber(1.0f, 0.71f, 0.33f, 1), grey(0.55f, 0.58f, 0.63f, 1);
            ImVec2 p = ImGui::GetCursorScreenPos();
            ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(p.x + 9, p.y + 11), 8, ImGui::ColorConvertFloat4ToU32(ok ? green : red));
            ImGui::Dummy(ImVec2(22, 22));  ImGui::SameLine();
            if (ok) ImGui::TextColored(green, "LINK OK");  else ImGui::TextColored(red, s.seen ? "LINK LOST" : "waiting for a drone on UDP %d", listen_port);
            if (ok) {
                ImGui::SameLine(150);  ImGui::TextColored(s.armed ? amber : (s.prearm_ok ? green : grey), s.armed ? "ARMED" : (s.prearm_ok ? "ready to arm" : "not ready"));
                ImGui::SameLine(300);  ImGui::Text("%s, %s", GcsLink::mode_name(s.custom_mode), GcsLink::pos_name(s.custom_mode));
                ImGui::SameLine(560);  ImGui::TextColored(s.gps_ok ? green : amber, s.gps_ok ? "GPS ok" : "no GPS");
                ImGui::SameLine(650);
                if (s.volts > 0) ImGui::Text("battery %.2f V  %.1f A%s", s.volts, s.amps, s.remaining_pct >= 0 ? ("  " + std::to_string(s.remaining_pct) + " %").c_str() : "");
                else ImGui::TextDisabled("battery: not reported");
                ImGui::SameLine(D.x - 330);  ImGui::TextDisabled("vehicle %d   %.0f fps", s.sysid, ImGui::GetIO().Framerate);
            }
        }
        ImGui::End();

        // ---------------- instruments ----------------
        ImGui::SetNextWindowPos(ImVec2(10, 78), once);  ImGui::SetNextWindowSize(ImVec2(590, 492), once);
        ImGui::Begin("Instruments");
        {
            ImDrawList* dl = ImGui::GetWindowDrawList();
            const ImVec2 o = ImGui::GetCursorScreenPos();
            const float hw = 380, hh = 290;
            value_tape(dl, ImVec2(o.x, o.y), ImVec2(86, hh), s.rel_alt_m, 12.0f, 0.5f, "m");
            horizon(dl, ImVec2(o.x + 96, o.y), ImVec2(hw, hh), ok ? s.roll : 0, ok ? s.pitch : 0);
            centre_bar(dl, ImVec2(o.x + 96 + hw + 10, o.y), ImVec2(30, hh), -s.vd, 3.0f, IM_COL32(60, 190, 130, 255));
            dl->AddText(ImVec2(o.x + 96 + hw + 6, o.y + hh + 4), IM_COL32(150, 155, 165, 255), "climb");
            compass_tape(dl, ImVec2(o.x + 96, o.y + hh + 30), ImVec2(hw, 34), s.heading_deg);
            ImGui::Dummy(ImVec2(0, hh + 74));
            ImGui::Text("roll %+.1f   pitch %+.1f   heading %03.0f deg", s.roll * 180 / PI_F, s.pitch * 180 / PI_F, s.heading_deg);
            ImGui::Text("climb %+.2f m/s    speed over ground %.1f m/s", -s.vd, std::sqrt(s.vn * s.vn + s.ve * s.ve));
            ImGui::TextDisabled("%.6f, %.6f   height %.2f m above where it started", s.lat_deg, s.lon_deg, s.rel_alt_m);
        }
        ImGui::End();

        // ---------------- controls ----------------
        ImGui::SetNextWindowPos(ImVec2(610, 78), once);  ImGui::SetNextWindowSize(ImVec2(300, 360), once);
        ImGui::Begin("Controls");
        {
            ImGui::BeginDisabled(!ok);
            if (ImGui::Button(s.armed ? "Disarm" : "Arm", ImVec2(130, 36))) { if (s.armed) link.disarm(force); else link.arm(); }
            ImGui::SameLine();  ImGui::Checkbox("force", &force);
            ImGui::SetNextItemWidth(-FLT_MIN);
            ImGui::SliderFloat("##h", &takeoff_h, 1.0f, 50.0f, "take off to %.0f m");
            if (ImGui::Button("Take off", ImVec2(130, 36))) link.takeoff(takeoff_h);
            ImGui::SameLine();
            if (ImGui::Button("Land", ImVec2(130, 36))) link.land();
            if (ImGui::Button("Hold position", ImVec2(270, 30))) link.hold_position();
            ImGui::SetNextItemWidth(130);  ImGui::InputFloat("north m", &goto_n, 1.0f, 10.0f, "%.0f");
            ImGui::SetNextItemWidth(130);  ImGui::InputFloat("east m", &goto_e, 1.0f, 10.0f, "%.0f");
            if (ImGui::Button("Fly to that spot", ImVec2(270, 30)) && s.have_home) {
                // (0, 0) is the drone's own start; the command carries a latitude and longitude, like every MAVLink ground station
                double npd, epd;  geo::metres_per_degree(s.home_lat_deg, npd, epd);
                link.go_to(s.home_lat_deg + goto_n / npd, s.home_lon_deg + goto_e / epd);
            }
            ImGui::EndDisabled();
            ImGui::Separator();
            const AckEntry& a = link.last_ack();
            if (a.serial > 0) ImGui::Text("last answer: %s: %s", command_words(a.command), ack_words(a.result));
            else ImGui::TextDisabled("no commands sent yet");
            ImGui::TextDisabled("force: disarm even in the air");
        }
        ImGui::End();

        // ---------------- messages from the drone ----------------
        ImGui::SetNextWindowPos(ImVec2(610, 448), once);  ImGui::SetNextWindowSize(ImVec2(300, 122), once);
        ImGui::Begin("Messages");
        {
            for (auto& l : link.log()) ImGui::TextUnformatted(l.c_str());
            if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 5) ImGui::SetScrollHereY(1.0f);
        }
        ImGui::End();

        // ---------------- map: the drone from above, north up ----------------
        ImGui::SetNextWindowPos(ImVec2(920, 78), once);  ImGui::SetNextWindowSize(ImVec2(360, 492), once);
        ImGui::Begin("Map");
        {
            double dn = 0, de = 0, tn = 0, te = 0;
            if (s.have_home) to_map(s, s.lat_deg, s.lon_deg, dn, de);
            const bool tgt = s.have_home && s.have_target && s.custom_mode >> 8;
            if (tgt) to_map(s, s.target_lat_deg, s.target_lon_deg, tn, te);
            // zoom so the drone, its start and its target are all in view (never closer than 15 m across)
            double span = 15.0;
            span = std::max({span, std::fabs(dn) * 1.3, std::fabs(de) * 1.3, tgt ? std::fabs(tn) * 1.3 : 0.0, tgt ? std::fabs(te) * 1.3 : 0.0});
            for (const PlanPoint& pp : plan) span = std::max({span, std::fabs((double)pp.n) * 1.3, std::fabs((double)pp.e) * 1.3});
            const ImVec2 av = ImGui::GetContentRegionAvail();
            const double asp = av.x / std::max(1.0f, av.y - 40);
            const double xh = asp >= 1 ? span * asp : span, yh = asp >= 1 ? span : span / asp;
            if (ImPlot::BeginPlot("##map", ImVec2(-1, av.y - 24), ImPlotFlags_NoMouseText | ImPlotFlags_NoLegend)) {
                ImPlot::SetupAxes("east m", "north m", ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
                ImPlot::SetupAxisLimits(ImAxis_X1, -xh, xh, ImGuiCond_Always);
                ImPlot::SetupAxisLimits(ImAxis_Y1, -yh, yh, ImGuiCond_Always);
                const double zx = 0, zy = 0;
                if (!hist.t.empty()) ImPlot::PlotLine("track", hist.pe.data(), hist.pn.data(), (int)hist.t.size());
                ImPlot::PlotScatter("start", &zx, &zy, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Square, ImPlotProp_MarkerSize, 8.0f));
                if (tgt) ImPlot::PlotScatter("target", &te, &tn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Cross, ImPlotProp_MarkerSize, 12.0f));
                if (s.have_home) ImPlot::PlotScatter("drone", &de, &dn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Diamond, ImPlotProp_MarkerSize, 10.0f));
                if (!plan.empty()) {                                                   // the planned mission: a line through numbered points
                    std::vector<double> px, py;  for (const PlanPoint& pp : plan) { px.push_back(pp.e);  py.push_back(pp.n); }
                    ImPlot::PlotLine("plan", px.data(), py.data(), (int)px.size());
                    ImPlot::PlotScatter("points", px.data(), py.data(), (int)px.size(), ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Circle, ImPlotProp_MarkerSize, 6.0f));
                    for (size_t i = 0; i < plan.size(); ++i) { char t[16];  std::snprintf(t, sizeof t, "%d", (int)i + 1);  ImPlot::PlotText(t, px[i], py[i], ImVec2(9, -9)); }
                }
                if (ImPlot::IsPlotHovered() && ImGui::IsMouseDoubleClicked(0)) {       // a double click picks the spot to fly to
                    const ImPlotPoint m = ImPlot::GetPlotMousePos();
                    goto_e = (float)std::round(m.x);  goto_n = (float)std::round(m.y);
                }
                ImPlot::EndPlot();
            }
            ImGui::TextDisabled("double-click the map to pick a spot");
        }
        ImGui::End();

        // ---------------- graphs ----------------
        ImGui::SetNextWindowPos(ImVec2(10, 580), once);  ImGui::SetNextWindowSize(ImVec2(900, 310), once);
        ImGui::Begin("Graphs");
        {
            const float half = (ImGui::GetContentRegionAvail().x - 8) / 2;
            const double t1 = std::max(30.0, now), t0 = t1 - 30.0;
            if (ImPlot::BeginPlot("Height and climb", ImVec2(half, -FLT_MIN), ImPlotFlags_NoMouseText)) {
                double lo, hi;  fit_y(hist.t, t0, hist.alt, hist.climb, 2.0, lo, hi);
                ImPlot::SetupAxes("s", "m, m/s", ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
                ImPlot::SetupAxisLimits(ImAxis_X1, t0, t1, ImGuiCond_Always);
                ImPlot::SetupAxisLimits(ImAxis_Y1, lo, hi, ImGuiCond_Always);
                ImPlot::SetupLegend(ImPlotLocation_NorthWest, ImPlotLegendFlags_Outside);
                if (!hist.t.empty()) {
                    ImPlot::PlotLine("height", hist.t.data(), hist.alt.data(), (int)hist.t.size());
                    ImPlot::PlotLine("climb", hist.t.data(), hist.climb.data(), (int)hist.t.size());
                }
                ImPlot::EndPlot();
            }
            ImGui::SameLine();
            if (ImPlot::BeginPlot("Roll and pitch", ImVec2(half, -FLT_MIN), ImPlotFlags_NoMouseText)) {
                double lo, hi;  fit_y(hist.t, t0, hist.roll, hist.pitch, 10.0, lo, hi);
                ImPlot::SetupAxes("s", "degrees", ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
                ImPlot::SetupAxisLimits(ImAxis_X1, t0, t1, ImGuiCond_Always);
                ImPlot::SetupAxisLimits(ImAxis_Y1, lo, hi, ImGuiCond_Always);
                ImPlot::SetupLegend(ImPlotLocation_NorthWest, ImPlotLegendFlags_Outside);
                if (!hist.t.empty()) {
                    ImPlot::PlotLine("roll", hist.t.data(), hist.roll.data(), (int)hist.t.size());
                    ImPlot::PlotLine("pitch", hist.t.data(), hist.pitch.data(), (int)hist.t.size());
                }
                ImPlot::EndPlot();
            }
        }
        ImGui::End();

        // ---------------- mission: a list of places to fly to, one after the other ----------------
        ImGui::SetNextWindowPos(ImVec2(920, 580), once);  ImGui::SetNextWindowSize(ImVec2(360, 310), once);
        ImGui::Begin("Mission");
        {
            const MissionLink& ml = link.mission();
            if (ml.download_serial != seen_download) {                       // the drone's list has arrived: it becomes our plan
                seen_download = ml.download_serial;  plan.clear();  land_end = false;
                for (const Waypoint& w : ml.items) {
                    double n, e;  to_map(s, w.lat_deg, w.lon_deg, n, e);
                    if (w.land) { land_end = true;  continue; }
                    PlanPoint pp;  pp.n = (float)std::round(n * 10) / 10;  pp.e = (float)std::round(e * 10) / 10;  pp.h = w.height_m;  pp.hold = w.hold_s;  plan.push_back(pp);
                }
            }
            const bool running = ok && ((s.custom_mode >> 16) & 1);
            if (!ok) ImGui::TextDisabled("no drone");
            else if (running) ImGui::TextColored(ImVec4(0.24f, 0.86f, 0.59f, 1), "flying: item %d of %d", ml.current + 1, ml.total);
            else ImGui::Text("the drone holds %d item%s", ml.total, ml.total == 1 ? "" : "s");
            if (ml.phase == MissionLink::Uploading) { ImGui::SameLine();  ImGui::TextDisabled("sending..."); }
            else if (ml.phase == MissionLink::Downloading) { ImGui::SameLine();  ImGui::TextDisabled("fetching..."); }
            else if (ml.result_serial > 0) { ImGui::SameLine();  ImGui::TextDisabled("| %s", mission_words(ml.last_result)); }

            ImGui::BeginChild("##plan", ImVec2(0, 100), true);
            int del = -1;
            for (size_t i = 0; i < plan.size(); ++i) {
                ImGui::PushID((int)i);
                ImGui::Text("%zu", i + 1);  ImGui::SameLine(26);
                ImGui::SetNextItemWidth(52);  ImGui::InputFloat("##n", &plan[i].n, 0, 0, "%.0f");  ImGui::SameLine();
                ImGui::SetNextItemWidth(52);  ImGui::InputFloat("##e", &plan[i].e, 0, 0, "%.0f");  ImGui::SameLine();
                ImGui::SetNextItemWidth(44);  ImGui::InputFloat("##h", &plan[i].h, 0, 0, "%.0f");  ImGui::SameLine();
                ImGui::SetNextItemWidth(40);  ImGui::InputFloat("##w", &plan[i].hold, 0, 0, "%.0f");  ImGui::SameLine();
                if (ImGui::SmallButton("x")) del = (int)i;
                ImGui::PopID();
            }
            if (del >= 0) plan.erase(plan.begin() + del);
            if (plan.empty()) ImGui::TextDisabled("empty: pick a spot on the map, then Add");
            else ImGui::TextDisabled("north m, east m, height m, wait s");
            ImGui::EndChild();

            ImGui::SetNextItemWidth(60);  ImGui::InputFloat("height", &plan_h, 0, 0, "%.0f m");  ImGui::SameLine();
            if (ImGui::Button("Add the picked spot") && plan.size() < (size_t)MISSION_MAX) { PlanPoint pp;  pp.n = goto_n;  pp.e = goto_e;  pp.h = plan_h;  plan.push_back(pp); }
            ImGui::Checkbox("land at the last point", &land_end);  ImGui::SameLine();
            if (ImGui::SmallButton("clear plan")) plan.clear();
            ImGui::BeginDisabled(!ok);
            if (ImGui::Button("Send to drone", ImVec2(106, 28)) && s.have_home && !plan.empty()) {
                double npd, epd;  geo::metres_per_degree(s.home_lat_deg, npd, epd);
                std::vector<Waypoint> out;
                for (const PlanPoint& pp : plan) {
                    Waypoint w;  w.lat_deg = s.home_lat_deg + pp.n / npd;  w.lon_deg = s.home_lon_deg + pp.e / epd;  w.height_m = std::clamp(pp.h, 0.5f, 100.0f);  w.hold_s = std::max(0.0f, pp.hold);
                    out.push_back(w);
                }
                if (land_end) { Waypoint w = out.back();  w.land = true;  w.hold_s = 0;  out.push_back(w); }
                link.upload_mission(out);
            }
            ImGui::SameLine();  if (ImGui::Button("Get from drone", ImVec2(106, 28))) link.download_mission();
            ImGui::SameLine();  if (ImGui::Button("Clear drone", ImVec2(106, 28))) link.clear_mission();
            if (ImGui::Button("Start mission", ImVec2(160, 30))) link.start_mission();
            ImGui::SameLine();  if (ImGui::Button("Stop (hold)", ImVec2(160, 30))) link.hold_position();
            ImGui::EndDisabled();
        }
        ImGui::End();

        // ---------------- parameters ----------------
        ImGui::SetNextWindowPos(ImVec2(1290, 78), once);  ImGui::SetNextWindowSize(ImVec2(300, 812), once);
        ImGui::Begin("Parameters");
        {
            ImGui::BeginDisabled(!ok);
            if (ImGui::Button("Read again")) { link.request_params();  params_asked_at = now; }
            ImGui::SameLine();
            if (ImGui::Button("Save on the drone")) link.save_params();
            ImGui::EndDisabled();
            ImGui::TextDisabled("%zu of %d.  Type a number, press Enter.", link.params().size(), link.params_expected());
            ImGui::TextDisabled("It answers with the value in use.");
            ImGui::Separator();
            std::vector<const ParamEntry*> sorted;  for (auto& p : link.params()) sorted.push_back(&p);
            std::sort(sorted.begin(), sorted.end(), [](const ParamEntry* a, const ParamEntry* b) { return a->index < b->index; });
            for (const ParamEntry* p : sorted) {
                float v = p->value;
                ImGui::SetNextItemWidth(150);
                ImGui::PushID(p->name.c_str());
                if (ImGui::InputFloat("##v", &v, 0, 0, "%.4f", ImGuiInputTextFlags_EnterReturnsTrue)) link.set_param(p->name, v);
                ImGui::PopID();
                ImGui::SameLine();  ImGui::TextUnformatted(p->name.c_str());
            }
        }
        ImGui::End();

        gui::frame_end();
        glfwSwapBuffers(win);
    }
    gui::plots_shutdown();  gui::shutdown();
    glfwDestroyWindow(win);  glfwTerminate();
    return 0;
}
