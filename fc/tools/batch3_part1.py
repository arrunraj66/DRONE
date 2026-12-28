# tools/batch3_part1.py: changes for batch 3 (data only; tools/batch3.py applies them)
H = []
H.append(('libs/tlog.h', r'''
// writes samples to a file, at most one every `min_period_s`
''', r'''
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
'''))
H.append(('libs/param_info.h', r'''        {"FENCE_ALT",    "Safety",     "m",   0, 500,   "Flying higher than this is stopped. 0 turns it off."},
    };
''', r'''        {"FENCE_ALT",    "Safety",     "m",   0, 500,   "Flying higher than this is stopped. 0 turns it off."},
        {"INS_ACC_OFF_X", "Calibration", "m/s2", -3, 3, "Accelerometer offset, X axis: taken off every reading. Set by the Calibrate tab (six sides)."},
        {"INS_ACC_OFF_Y", "Calibration", "m/s2", -3, 3, "Accelerometer offset, Y axis: taken off every reading. Set by the Calibrate tab (six sides)."},
        {"INS_ACC_OFF_Z", "Calibration", "m/s2", -3, 3, "Accelerometer offset, Z axis: taken off every reading. Set by the Calibrate tab (six sides)."},
        {"INS_ACC_SCL_X", "Calibration", "", 0.8, 1.2, "Accelerometer scale, X axis: the reading is multiplied by it after the offset. 1 = no change."},
        {"INS_ACC_SCL_Y", "Calibration", "", 0.8, 1.2, "Accelerometer scale, Y axis: the reading is multiplied by it after the offset. 1 = no change."},
        {"INS_ACC_SCL_Z", "Calibration", "", 0.8, 1.2, "Accelerometer scale, Z axis: the reading is multiplied by it after the offset. 1 = no change."},
        {"INS_GYR_OFF_X", "Calibration", "rad/s", -0.2, 0.2, "Gyro offset, X axis: what it reads when the drone is not turning. Taken off every reading."},
        {"INS_GYR_OFF_Y", "Calibration", "rad/s", -0.2, 0.2, "Gyro offset, Y axis: what it reads when the drone is not turning. Taken off every reading."},
        {"INS_GYR_OFF_Z", "Calibration", "rad/s", -0.2, 0.2, "Gyro offset, Z axis: what it reads when the drone is not turning. Taken off every reading."},
        {"MAG_OFS_X", "Calibration", "uT", -200, 200, "Compass offset, X axis of the chip: the field made by the drone itself. Set by the Calibrate tab."},
        {"MAG_OFS_Y", "Calibration", "uT", -200, 200, "Compass offset, Y axis of the chip: the field made by the drone itself. Set by the Calibrate tab."},
        {"MAG_OFS_Z", "Calibration", "uT", -200, 200, "Compass offset, Z axis of the chip: the field made by the drone itself. Set by the Calibrate tab."},
    };
'''))
H.append(('libs/hitl_proto.h', r'''namespace hitl {
enum : uint8_t { CFG = 1, SENSORS = 2, ACT = 3 };
enum : uint8_t { NEW_BARO = 1, NEW_MAG = 2, NEW_GPS = 4 };
#pragma pack(push, 1)
struct CfgMsg    { double hover, climb, mix[12], mag_q[4], mag_off[3]; };
struct SensorMsg { uint64_t t_us; uint8_t flags, armed, waiting, mode; float target_m, throttle, roll, pitch, yaw;
                   float gyro[3], accel[3], baro_pa, mag[3]; double lat, lon; float alt, vel[3]; uint8_t fix, sats; };
struct ActMsg    { uint64_t t_us; float motor[4]; uint8_t armed, waiting, mode; float roll, pitch, yaw, height; uint32_t cycles, bad; };
''', r'''namespace hitl {
// MAV_UP / MAV_DOWN carry the ground station's MAVLink bytes, when the BOARD is the autopilot (batch 3).
enum : uint8_t { CFG = 1, SENSORS = 2, ACT = 3, MAV_UP = 4, MAV_DOWN = 5 };
enum : uint8_t { NEW_BARO = 1, NEW_MAG = 2, NEW_GPS = 4 };
#pragma pack(push, 1)
// autopilot: 0 = the PC says arm / take off / land (viewer). 1 = the board takes its orders over MAVLink (sitl --hitl).
struct CfgMsg    { double hover, climb, mix[12], mag_q[4], mag_off[3]; uint8_t autopilot; };
struct SensorMsg { uint64_t t_us; uint8_t flags, armed, waiting, mode; float target_m, throttle, roll, pitch, yaw;
                   float gyro[3], accel[3], baro_pa, mag[3]; double lat, lon; float alt, vel[3]; uint8_t fix, sats; float volts, amps, batt_pct; };
struct ActMsg    { uint64_t t_us; float motor[4]; uint8_t armed, waiting, mode; float roll, pitch, yaw, height; uint32_t cycles, bad; };
'''))
H.append(('gcs/logs_page.h', r'''// open one, see two of its signals as graphs, and a table with the lowest, highest and average of every column.
#pragma once
''', r'''// open one, see two of its signals as graphs, and a table with the lowest, highest and average of every column.
// A second file can be laid over the first to compare two flights, and a flight can be written as a .kml file (batch 3).
#pragma once
'''))
H.append(('gcs/logs_page.h', r'''#include "tlog.h"
#include "mav_gcs.h"
''', r'''#include "tlog.h"
#include "kml.h"
#include "mav_gcs.h"
'''))
H.append(('gcs/logs_page.h', r'''    tlog::Log log;
    int pick[2] = {4, 1};                                // which two columns the graphs show: height and roll to begin with
''', r'''    tlog::Log log;
    tlog::Log other;  std::string other_name, kml_msg;      // the flight laid over the first one
    bool align = true;                                      // shift both so take-off is at 0 s
    int pick[2] = {4, 1};                                // which two columns the graphs show: height and roll to begin with
'''))
H.append(('gcs/logs_page.h', r'''        if (ImGui::Selectable((f + (cur ? "   (recording)" : "")).c_str(), st.loaded == f)) {
            st.log = tlog::load(st.dir + "/" + f);  st.loaded = f;
        }
''', r'''        if (ImGui::Selectable((f + (cur ? "   (recording)" : "")).c_str(), st.loaded == f)) {
            st.log = tlog::load(st.dir + "/" + f);  st.loaded = f;  st.kml_msg.clear();
        }
'''))
H.append(('gcs/logs_page.h', r'''    if (lg.rows.size() < 2) { ImGui::TextDisabled("too short to draw");  return; }
    const float half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2;
    col_combo("##g0", st.pick[0], half);  ImGui::SameLine();  col_combo("##g1", st.pick[1], half);
    const std::vector<double> t = lg.column(0);
    const float ph = std::max(120.0f, ImGui::GetContentRegionAvail().y * 0.5f);
''', r'''    if (lg.rows.size() < 2) { ImGui::TextDisabled("too short to draw");  return; }
    if (ImGui::Button("Export KML")) {
        const std::string out = st.dir + "/" + st.loaded.substr(0, st.loaded.rfind('.')) + ".kml";
        size_t n = 0;  const std::string text = kml::track(lg, st.loaded, &n);
        if (!n) st.kml_msg = "no positions in this log: nothing to draw on a map";
        else st.kml_msg = kml::save(out, text) ? "wrote " + out + " (" + std::to_string(n) + " points)" : "cannot write " + out;
    }
    ImGui::SameLine();  ImGui::TextUnformatted("compare with");  ImGui::SameLine();
    ImGui::SetNextItemWidth(300);
    if (ImGui::BeginCombo("##other", st.other_name.empty() ? "(nothing)" : st.other_name.c_str())) {
        if (ImGui::Selectable("(nothing)", st.other_name.empty())) { st.other_name.clear();  st.other = tlog::Log(); }
        for (const std::string& f : st.files) if (f != st.loaded && ImGui::Selectable(f.c_str(), f == st.other_name)) { st.other = tlog::load(st.dir + "/" + f);  st.other_name = f; }
        ImGui::EndCombo();
    }
    const bool two = !st.other_name.empty() && st.other.ok && st.other.rows.size() >= 2;
    if (two) { ImGui::SameLine();  ImGui::Checkbox("line up at take-off", &st.align); }
    if (!st.kml_msg.empty()) ImGui::TextWrapped("%s", st.kml_msg.c_str());
    double za = 0, zb = 0;                                   // what to take off each file's clock
    if (two && st.align) {
        const double ta = tlog::takeoff_time(lg), tb = tlog::takeoff_time(st.other);
        if (ta >= 0 && tb >= 0) { za = ta;  zb = tb; }
        else ImGui::TextDisabled("one of them never took off: lined up at the start instead");
    }
    const float half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2;
    col_combo("##g0", st.pick[0], half);  ImGui::SameLine();  col_combo("##g1", st.pick[1], half);
    std::vector<double> t = lg.column(0), u;
    for (double& v : t) v -= za;
    if (two) { u = st.other.column(0);  for (double& v : u) v -= zb; }
    const float ph = std::max(120.0f, ImGui::GetContentRegionAvail().y * 0.5f);
'''))
H.append(('gcs/logs_page.h', r'''            ImPlot::SetupAxes("s", nullptr, ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlot::PlotLine(tlog::col_name(st.pick[k]), t.data(), y.data(), (int)t.size());
            ImPlot::EndPlot();
        }
    }
    if (ImGui::BeginTable("##stats", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("column");  ImGui::TableSetupColumn("lowest");  ImGui::TableSetupColumn("highest");  ImGui::TableSetupColumn("average");
        ImGui::TableHeadersRow();
''', r'''            ImPlot::SetupAxes("s", nullptr, ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlot::SetupLegend(ImPlotLocation_NorthEast, ImPlotLegendFlags_Horizontal);
            ImPlot::PlotLine(tlog::col_name(st.pick[k]), t.data(), y.data(), (int)t.size());
            if (two) {
                const std::vector<double> y2 = st.other.column(st.pick[k]);
                ImPlot::PlotLine((std::string(tlog::col_name(st.pick[k])) + " (other)").c_str(), u.data(), y2.data(), (int)u.size());
            }
            ImPlot::EndPlot();
        }
        if (two) {
            const tlog::Diff d = tlog::difference(lg, st.other, st.pick[k], za - zb);
            if (d.n) ImGui::TextDisabled("%s: typical difference %.3f, biggest %.3f, over %.1f s", tlog::col_name(st.pick[k]), d.rms, d.worst, d.seconds);
            else ImGui::TextDisabled("the two flights do not overlap in time");
        }
    }
    if (ImGui::BeginTable("##stats", two ? 5 : 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("column");  ImGui::TableSetupColumn("lowest");  ImGui::TableSetupColumn("highest");  ImGui::TableSetupColumn("average");
        if (two) ImGui::TableSetupColumn("other average");
        ImGui::TableHeadersRow();
'''))
H.append(('gcs/logs_page.h', r'''            ImGui::TableNextColumn();  ImGui::Text("%.3f", s.lo);  ImGui::TableNextColumn();  ImGui::Text("%.3f", s.hi);  ImGui::TableNextColumn();  ImGui::Text("%.3f", s.mean);
        }
''', r'''            ImGui::TableNextColumn();  ImGui::Text("%.3f", s.lo);  ImGui::TableNextColumn();  ImGui::Text("%.3f", s.hi);  ImGui::TableNextColumn();  ImGui::Text("%.3f", s.mean);
            if (two) { ImGui::TableNextColumn();  ImGui::Text("%.3f", tlog::stats(st.other.column(c)).mean); }
        }
'''))
H.append(('gcs/plan_page.h', r'''#include "pattern_panel.h"

''', r'''#include "pattern_panel.h"
#include "kml.h"

'''))
H.append(('gcs/plan_page.h', r'''    ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::InputText("##file", st.file, sizeof st.file);
    if (ImGui::Button("Save", ImVec2(80, 26))) save_file(st, s);
    ImGui::SameLine();  if (ImGui::Button("Load", ImVec2(80, 26))) load_file(st, s);
    if (!st.files_read) read_files(st);
''', r'''    ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::InputText("##file", st.file, sizeof st.file);
    if (ImGui::Button("Save", ImVec2(62, 26))) save_file(st, s);
    ImGui::SameLine();  if (ImGui::Button("Load", ImVec2(62, 26))) load_file(st, s);
    ImGui::SameLine();  if (ImGui::Button("KML", ImVec2(62, 26))) {          // the plan as a map file, next to the plan file
        bool known;  const geo::Origin o = drone_origin(s, known);
        std::filesystem::path out(st.file);  out.replace_extension(".kml");  std::error_code ec;
        if (out.has_parent_path()) std::filesystem::create_directories(out.parent_path(), ec);
        st.msg = kml::save(out.string(), kml::mission(st.plan, o, out.stem().string())) ? "wrote " + out.string() + (known ? "" : " (no drone: the start is the simulator's example place)")
                                                                                       : "cannot write " + out.string();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("write the route, fences and rally points as a .kml file for Google Earth");
    if (!st.files_read) read_files(st);
'''))
H.append(('gcs/setup_page.h', r'''// setup_page.h: the SETUP page of the ground station (piece M7): the "before you fly" checklist, the six safety numbers with a sentence that says what
// each one does, and a "sit still" test of the attitude estimate. Calibration and the radio need the real board: the page says so.
#pragma once
''', r'''// setup_page.h: the SETUP page of the ground station (piece M7): the "before you fly" checklist, the six safety numbers with a sentence that says what
// each one does, and a "sit still" test of the attitude estimate. The calibration wizards are in calib_tab.h, the voice settings below.
// The radio needs the real board: the page says so.
#pragma once
'''))
H.append(('gcs/setup_page.h', r'''#include "sensor_panel.h"

''', r'''#include "sensor_panel.h"
#include "calib_tab.h"
#include "voice.h"

'''))
H.append(('gcs/setup_page.h', r'''    sensorui::State sens;                                 // the graphs of the Sensors tab
    std::string active;  float live = 0;                  // the failsafe slider being dragged
''', r'''    sensorui::State sens;                                 // the graphs of the Sensors tab
    calibui::State cal;                                   // the calibration wizards
    std::string active;  float live = 0;                  // the failsafe slider being dragged
'''))
H.append(('gcs/setup_page.h', r'''    ImGui::Separator();
    ImGui::TextColored(gui::col().amber, "CALIBRATION AND RADIO: NEED THE REAL BOARD");
    ImGui::TextWrapped("Accelerometer and compass calibration measure the real sensor in six positions or while turning the whole drone; the simulator's sensors "
                       "are perfect, so there is nothing to calibrate. The same goes for the radio sticks: the simulator has none. "
                       "These buttons come with the HITL piece, when real sensors are connected.");
    ImGui::TextWrapped("Flight modes: this drone has no mode switch to configure. Its modes are chosen by commands on the DATA and PLAN pages "
''', r'''    ImGui::Separator();
    ImGui::TextColored(gui::col().amber, "RADIO: NEEDS THE REAL BOARD");
    ImGui::TextWrapped("Radio stick calibration needs a real radio receiver; the simulator has none. Sensor calibration is on the Calibrate tab.");
    ImGui::TextWrapped("Flight modes: this drone has no mode switch to configure. Its modes are chosen by commands on the DATA and PLAN pages "
'''))
