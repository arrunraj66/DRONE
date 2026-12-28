# tools/batch3_part2.py: changes for batch 3 (data only; tools/batch3.py applies them)
H = []
H.append(('gcs/setup_page.h', r'''
inline void setup_page(State& st, GcsLink& link, const VehicleState& s, bool ok, double now) {
    gcsui::place("Setup", 0.0f, 0.0f, 0.62f, 1.0f);
''', r'''
inline void voice_tab(voice::Speaker& v) {
    ImGui::Checkbox("speak out loud", &v.on);
    if (v.program.empty()) ImGui::TextColored(gui::col().amber, "no speech program found. In a terminal: sudo apt install speech-dispatcher espeak-ng   then start gcs again");
    else ImGui::TextDisabled("speaking with %s", v.program.c_str());
    ImGui::Separator();
    ImGui::Checkbox("armed, take-off, landing, link", &v.opt.state);
    ImGui::Checkbox("height, every step", &v.opt.height);
    ImGui::SameLine();  ImGui::SetNextItemWidth(140);  ImGui::SliderFloat("##every", &v.opt.every_m, 5, 50, "%.0f m");
    ImGui::Checkbox("battery low and critical", &v.opt.battery);
    ImGui::Checkbox("waypoints, warnings and failsafes", &v.opt.messages);
    ImGui::BeginDisabled(!v.on || v.program.empty());
    if (ImGui::Button("Say a test sentence")) v.add({"ground station voice test", true});
    ImGui::EndDisabled();
    ImGui::Separator();
    ImGui::TextDisabled("last call-outs (listed even when speaking is off):");
    for (const std::string& t : v.history) ImGui::BulletText("%s", t.c_str());
}

inline void setup_page(State& st, GcsLink& link, const VehicleState& s, voice::Speaker& speaker, bool ok, double now) {
    gcsui::place("Setup", 0.0f, 0.0f, 0.62f, 1.0f);
'''))
H.append(('gcs/setup_page.h', r'''        if (ImGui::BeginTabItem("Sensors")) { ImGui::BeginChild("##s");  sensorui::panel(st.sens, link, ok, (uint64_t)(now * 1e6), now);  ImGui::EndChild();  ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Sit still")) { ImGui::BeginChild("##still");  still_tab(st, s, ok, now);  ImGui::EndChild();  ImGui::EndTabItem(); }
''', r'''        if (ImGui::BeginTabItem("Sensors")) { ImGui::BeginChild("##s");  sensorui::panel(st.sens, link, ok, (uint64_t)(now * 1e6), now);  ImGui::EndChild();  ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Calibrate")) { ImGui::BeginChild("##cal");  calibui::tab(st.cal, link, s, ok, now);  ImGui::EndChild();  ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Voice")) { ImGui::BeginChild("##voice");  voice_tab(speaker);  ImGui::EndChild();  ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Sit still")) { ImGui::BeginChild("##still");  still_tab(st, s, ok, now);  ImGui::EndChild();  ImGui::EndTabItem(); }
'''))
H.append(('gcs/gcs.cpp', r'''    planui::State plan_state;
    std::vector<std::string> shown_log;
''', r'''    planui::State plan_state;
    voice::Speaker speaker;
    std::vector<std::string> shown_log;
'''))
H.append(('gcs/gcs.cpp', r'''        if (ok && now - last_hist > 0.05) { hist.add((float)now, s);  last_hist = now; }
        // ask for the numbers when the link comes up, and again if the list is incomplete a few seconds later
''', r'''        if (ok && now - last_hist > 0.05) { hist.add((float)now, s);  last_hist = now; }
        {   // what is worth saying out loud
            callouts::In in;  in.seen = s.seen;  in.link_ok = ok;  in.armed = s.armed;  in.height_mode = (int)(s.custom_mode & 0xFF);
            in.height_m = s.rel_alt_m;  in.battery_pct = s.remaining_pct;
            in.low_pct = setupui::param_or(link, "BATT_LOW_PCT", 20);  in.crit_pct = setupui::param_or(link, "BATT_CRIT_PCT", 10);
            for (const callouts::Phrase& p : speaker.caller.update(now, in, link.texts(), speaker.opt)) speaker.add(p);
            speaker.pump();
        }
        // ask for the numbers when the link comes up, and again if the list is incomplete a few seconds later
'''))
H.append(('gcs/gcs.cpp', r'''
        if (shell.cur == 2) setupui::setup_page(setup_state, link, s, ok, now);

''', r'''
        if (shell.cur == 2) setupui::setup_page(setup_state, link, s, speaker, ok, now);

'''))
H.append(('link/mav_gcs.h', r'''#include <vector>
#include "geofence.h"
''', r'''#include <vector>
#include "callouts.h"
#include "geofence.h"
'''))
H.append(('link/mav_gcs.h', r'''    void release_load();                                 // open the servo / gripper
    void download_mission();                             // ask for the drone's list (arrives as mission().items)
''', r'''    void release_load();                                 // open the servo / gripper
    void sim_pose(int what, float roll_deg, float pitch_deg);   // SIMULATOR ONLY: 0 let go, 1 hold this attitude, 2 turn every way
    void download_mission();                             // ask for the drone's list (arrives as mission().items)
'''))
H.append(('link/mav_gcs.h', r'''    std::deque<std::string>& log() { return log_; }      // newest text last
    static const char* mode_name(uint32_t custom_mode);          // height part: "hold height", ...
''', r'''    std::deque<std::string>& log() { return log_; }      // newest text last
    const std::vector<callouts::Text>& texts() const { return texts_; }      // the drone's newest messages, numbered
    static const char* mode_name(uint32_t custom_mode);          // height part: "hold height", ...
'''))
H.append(('link/mav_gcs.h', r'''    std::deque<std::string> log_;
    long bad_ = 0;
''', r'''    std::deque<std::string> log_;
    std::vector<callouts::Text> texts_;  long text_serial_ = 0;
    long bad_ = 0;
'''))
H.append(('link/mav_gcs.cpp', r'''}
void GcsLink::set_param(const std::string& name, float value) {
''', r'''}
void GcsLink::sim_pose(int what, float roll_deg, float pitch_deg) { command(MAV_CMD_USER_1, (float)what, roll_deg, pitch_deg); }
void GcsLink::set_param(const std::string& name, float value) {
'''))
H.append(('link/mav_gcs.cpp', r'''                char buf[51] = {0};  std::memcpy(buf, t.text, 50);
                log_.push_back(buf);  while (log_.size() > 50) log_.pop_front();  break; }
            case MAVLINK_MSG_ID_PARAM_VALUE: {
''', r'''                char buf[51] = {0};  std::memcpy(buf, t.text, 50);
                log_.push_back(buf);  while (log_.size() > 50) log_.pop_front();
                char words[51] = {0};  std::memcpy(words, t.text, 50);
                texts_.push_back({++text_serial_, t.severity, words});  if (texts_.size() > 20) texts_.erase(texts_.begin());
                break; }
            case MAVLINK_MSG_ID_PARAM_VALUE: {
'''))
H.append(('link/mav_vehicle.h', r'''    MavVehicle(Transport& wire, int sysid = 1, std::string params_path = "");

''', r'''    MavVehicle(Transport& wire, int sysid = 1, std::string params_path = "");

    // SIMULATOR ONLY: how "hold the drone like this" (MAV_CMD_USER_1) reaches the simulator. Left empty on a real board.
    void (*sim_pose)(void* who, int what, double roll_deg, double pitch_deg) = nullptr;
    void* sim_pose_who = nullptr;

'''))
H.append(('link/mav_vehicle.cpp', r'''            else result = MAV_RESULT_DENIED;
        } else if (c.command == MAV_CMD_PREFLIGHT_STORAGE) {
''', r'''            else result = MAV_RESULT_DENIED;
        } else if (c.command == MAV_CMD_USER_1) {                             // SIMULATOR ONLY: hold the drone for calibration
            if (!sim_pose) result = MAV_RESULT_UNSUPPORTED;
            else if (flight.armed()) result = MAV_RESULT_DENIED;
            else { sim_pose(sim_pose_who, (int)std::lround(c.param1), c.param2, c.param7);  result = MAV_RESULT_ACCEPTED; }
        } else if (c.command == MAV_CMD_PREFLIGHT_STORAGE) {
'''))
H.append(('link/param_table.h', r'''#include <cstring>
#include <fstream>
#include <string>
''', r'''#include <cstring>
#ifndef FC_NO_FILES                  // the board has no files: it leaves out saving and loading
#include <fstream>
#endif
#include <string>
'''))
H.append(('link/param_table.h', r'''        {"HOVER_THR",   [](Params& p) { return &p.hover_throttle;       }, 0.05, 0.95},
    };
''', r'''        {"HOVER_THR",   [](Params& p) { return &p.hover_throttle;       }, 0.05, 0.95},
        // sensor calibration (batch 3): set by the Calibrate tab of the ground station
        {"INS_ACC_OFF_X", [](Params& p) { return &p.acc_off.x; }, -3, 3},
        {"INS_ACC_OFF_Y", [](Params& p) { return &p.acc_off.y; }, -3, 3},
        {"INS_ACC_OFF_Z", [](Params& p) { return &p.acc_off.z; }, -3, 3},
        {"INS_ACC_SCL_X", [](Params& p) { return &p.acc_scale.x; }, 0.8, 1.2},
        {"INS_ACC_SCL_Y", [](Params& p) { return &p.acc_scale.y; }, 0.8, 1.2},
        {"INS_ACC_SCL_Z", [](Params& p) { return &p.acc_scale.z; }, 0.8, 1.2},
        {"INS_GYR_OFF_X", [](Params& p) { return &p.gyro_off.x; }, -0.2, 0.2},
        {"INS_GYR_OFF_Y", [](Params& p) { return &p.gyro_off.y; }, -0.2, 0.2},
        {"INS_GYR_OFF_Z", [](Params& p) { return &p.gyro_off.z; }, -0.2, 0.2},
        {"MAG_OFS_X", [](Params& p) { return &p.mag_mount.offset.x; }, -200, 200},
        {"MAG_OFS_Y", [](Params& p) { return &p.mag_mount.offset.y; }, -200, 200},
        {"MAG_OFS_Z", [](Params& p) { return &p.mag_mount.offset.z; }, -200, 200},
    };
'''))
H.append(('link/param_table.h', r'''
// Saved as plain "NAME = value" lines in config/flight_params.cfg, next to your other config files.
''', r'''
#ifdef FC_NO_FILES
inline bool params_save(const Params&, const std::string&) { return false; }
#else
// Saved as plain "NAME = value" lines in config/flight_params.cfg, next to your other config files.
'''))
H.append(('link/param_table.h', r'''    return applied;
}
''', r'''    return applied;
}
#endif  // FC_NO_FILES
'''))
H.append(('link/hitl_host.h', r'''#include <string>
#include "flight.h"
''', r'''#include <string>
#include <utility>
#include <vector>
#include "flight.h"
'''))
H.append(('link/hitl_host.h', r'''    std::string error;
    bool connected() const { return (bool)port_; }
''', r'''    std::string error;
    std::vector<uint8_t> mav_down;       // MAVLink bytes the board has sent: take them and clear
    bool connected() const { return (bool)port_; }
'''))
H.append(('link/hitl_host.h', r'''
    bool connect(const std::string& path, const Params& p, int baud = 921600) {
        port_ = std::make_unique<SerialTransport>(path, baud);
        if (!port_->ok()) { port_.reset();  error = "cannot open " + path;  return false; }
        hitl::CfgMsg c{};
        c.hover = p.hover_throttle;  c.climb = p.takeoff_climb;
''', r'''
    bool connect(const std::string& path, const Params& p, int baud = 921600, bool autopilot = false) {
        auto s = std::make_unique<SerialTransport>(path, baud);
        if (!s->ok()) { port_.reset();  error = "cannot open " + path;  return false; }
        return connect_on(std::move(s), p, autopilot);
    }
    // the same over any transport (the tests use one that hands the bytes straight to the board's code)
    bool connect_on(std::unique_ptr<Transport> wire, const Params& p, bool autopilot) {
        port_ = std::move(wire);
        hitl::CfgMsg c{};
        c.autopilot = autopilot;
        c.hover = p.hover_throttle;  c.climb = p.takeoff_climb;
'''))
H.append(('link/hitl_host.h', r'''            if (exchange(hitl::CFG, &c, sizeof c, 300)) { error.clear();  return true; }
        port_.reset();  error = "no answer from the board";
        return false;
''', r'''            if (exchange(hitl::CFG, &c, sizeof c, 300)) { error.clear();  return true; }
        port_.reset();  error = "no answer from the board (is the hitl firmware on it the same version as this program?)";
        return false;
'''))
H.append(('link/hitl_host.h', r'''        hitl::SensorMsg m{};
        const ImuSample i = hal.read_imu();  const BaroSample b = hal.read_baro();
''', r'''        hitl::SensorMsg m{};
        fill(m, hal);
        m.armed = f.armed();  m.waiting = f.waiting();  m.mode = (uint8_t)f.mode();  m.target_m = (float)f.height_target();
        m.throttle = (float)throttle;  m.roll = (float)roll;  m.pitch = (float)pitch;  m.yaw = (float)yaw;
        return send_sensors(hal, m);
    }
    // The board is the autopilot: only sensors and battery go to it; arming and missions reach it through mav_up().
    bool step_auto(HalSim& hal, double volts, double amps, double batt_pct) {
        if (!port_) return false;
        hitl::SensorMsg m{};
        fill(m, hal);
        m.volts = (float)volts;  m.amps = (float)amps;  m.batt_pct = (float)batt_pct;
        return send_sensors(hal, m);
    }
    // ground station bytes for the board, a frame at a time, each one answered
    bool mav_up(const uint8_t* d, size_t n) {
        for (size_t at = 0; port_ && at < n; at += 128)
            if (!exchange(hitl::MAV_UP, d + at, n - at < 128 ? n - at : 128, 100)) return false;
        return (bool)port_;
    }
private:
    void fill(hitl::SensorMsg& m, HalSim& hal) {
        const ImuSample i = hal.read_imu();  const BaroSample b = hal.read_baro();
'''))
H.append(('link/hitl_host.h', r'''        m.t_us = hal.now_us();
        m.armed = f.armed();  m.waiting = f.waiting();  m.mode = (uint8_t)f.mode();  m.target_m = (float)f.height_target();
        m.throttle = (float)throttle;  m.roll = (float)roll;  m.pitch = (float)pitch;  m.yaw = (float)yaw;
        m.gyro[0] = (float)i.gyro.x;  m.gyro[1] = (float)i.gyro.y;  m.gyro[2] = (float)i.gyro.z;
''', r'''        m.t_us = hal.now_us();
        m.gyro[0] = (float)i.gyro.x;  m.gyro[1] = (float)i.gyro.y;  m.gyro[2] = (float)i.gyro.z;
'''))
