// calib_tab.h: the Calibrate tab of the SETUP page: gyro, accelerometer (six sides) and compass wizards.
// The readings are the drone's RAW sensor messages; the results are sent back as parameters (INS_*, MAG_OFS_*).
// With the simulator, buttons turn the simulated drone for you. With a real board you turn it by hand.
#pragma once
#include <cstdio>
#include <string>
#include <vector>
#include "calib.h"
#include "gcs_shell.h"
#include "mav_gcs.h"
#include "sensor_view.h"

namespace calibui {

struct State {
    enum Job { None, Gyro, Side, Compass } job = None;
    double start = 0;  uint64_t seen = 0;
    calib::Average avg;
    int side = 0;  Vec3 side_mean[calib::SIDES];
    std::vector<Vec3> mag;
    std::string gyro_msg, accel_msg, mag_msg;
    Vec3 gyro{0, 0, 0};  bool gyro_ok = false;
    calib::Accel accel;
    calib::Sphere sphere;
};

inline void send3(GcsLink& link, const char* stem, Vec3 v) {
    link.set_param(std::string(stem) + "_X", (float)v.x);  link.set_param(std::string(stem) + "_Y", (float)v.y);  link.set_param(std::string(stem) + "_Z", (float)v.z);
}
inline std::string vec_text(Vec3 v) { char b[80];  std::snprintf(b, sizeof b, "x %+.3f  y %+.3f  z %+.3f", v.x, v.y, v.z);  return b; }

// take in the newest reading (5 a second), and finish a job whose time is up
inline void collect(State& st, const sensorview::Sensors& s, double now) {
    if (st.job == State::None || !s.imu.have || s.imus[0].stamp_us == st.seen) return;
    st.seen = s.imus[0].stamp_us;
    const double age = now - st.start;
    if (st.job == State::Gyro) {
        st.avg.add(Vec3{s.imu.gx, s.imu.gy, s.imu.gz} * (1.0 / 57.2957795));
        if (age > 4.0) {
            const char* bad = calib::gyro_check(st.avg);
            st.gyro_ok = !bad;  st.gyro = st.avg.mean();
            st.gyro_msg = bad ? bad : "offset found (rad/s): " + vec_text(st.gyro);
            st.job = State::None;
        }
    } else if (st.job == State::Side) {
        if (age > 1.0) st.avg.add({s.imu.ax, s.imu.ay, s.imu.az});          // the first second: let it settle
        if (age > 3.5) {
            const char* bad = calib::side_check(st.side, st.avg);
            if (bad) st.accel_msg = bad;
            else {
                st.side_mean[st.side] = st.avg.mean();  ++st.side;  st.accel_msg = "recorded";
                if (st.side == calib::SIDES) {
                    st.accel = calib::solve_accel(st.side_mean);
                    st.accel_msg = st.accel.ok ? "done. offset (m/s2): " + vec_text(st.accel.offset) + "\nscale: " + vec_text(st.accel.scale)
                                               : "these six readings do not fit a working accelerometer: start again";
                }
            }
            st.job = State::None;
        }
    } else if (st.job == State::Compass && s.mag.have) {
        st.mag.push_back({s.mag.x, s.mag.y, s.mag.z});
    }
}

inline void tab(State& st, GcsLink& link, const VehicleState& vs, bool ok, double now) {
    const sensorview::Sensors s = sensorview::read(link.msg_stats(), (uint64_t)(now * 1e6));
    const bool can = ok && !vs.armed && s.imu.have;
    if (!can) st.job = State::None;
    collect(st, s, now);
    if (!ok) ImGui::TextDisabled("needs a link to the drone");
    else if (vs.armed) ImGui::TextDisabled("disarm first: calibration is done with the motors off");
    else if (!s.imu.have) ImGui::TextDisabled("waiting for raw sensor readings");
    ImGui::TextWrapped("The \"simulator\" buttons turn the simulated drone. With a real board, turn it by hand. To practise on faulty sensors, start: ./build/sitl --bad-sensors");
    const bool idle = st.job == State::None;

    ImGui::Separator();  ImGui::TextColored(gui::col().amber, "1. GYRO");
    ImGui::TextWrapped("Leave the drone still for 4 seconds.");
    ImGui::BeginDisabled(!can || !idle);
    if (ImGui::Button("Measure the gyro")) { st.job = State::Gyro;  st.start = now;  st.avg = {};  st.gyro_ok = false;  st.gyro_msg = "measuring..."; }
    ImGui::SameLine();  ImGui::BeginDisabled(!st.gyro_ok);
    if (ImGui::Button("Send to the drone##g")) { send3(link, "INS_GYR_OFF", st.gyro);  st.gyro_msg = "sent";  st.gyro_ok = false; }
    ImGui::EndDisabled();  ImGui::EndDisabled();
    if (!st.gyro_msg.empty()) ImGui::TextWrapped("%s", st.gyro_msg.c_str());

    ImGui::Separator();  ImGui::TextColored(gui::col().amber, "2. ACCELEROMETER (six sides)");
    if (st.side < calib::SIDES) {
        const calib::SideInfo& d = calib::side(st.side);
        ImGui::Text("side %d of 6: put it %s", st.side + 1, d.name);
        ImGui::BeginDisabled(!can || !idle);
        if (ImGui::Button("Turn it (simulator)")) link.sim_pose(1, (float)d.roll_deg, (float)d.pitch_deg);
        ImGui::SameLine();
        if (ImGui::Button("Record this side")) { st.job = State::Side;  st.start = now;  st.avg = {};  st.accel_msg = "hold it still..."; }
        ImGui::EndDisabled();
    } else {
        ImGui::BeginDisabled(!can || !idle || !st.accel.ok);
        if (ImGui::Button("Send to the drone##a")) {
            send3(link, "INS_ACC_OFF", st.accel.offset);  send3(link, "INS_ACC_SCL", st.accel.scale);
            link.sim_pose(0, 0, 0);  st.accel_msg = "sent";  st.accel.ok = false;
        }
        ImGui::EndDisabled();
    }
    ImGui::SameLine();
    if (ImGui::Button("Start again##a")) { st.side = 0;  st.job = State::None;  st.accel = {};  st.accel_msg.clear();  link.sim_pose(0, 0, 0); }
    if (!st.accel_msg.empty()) ImGui::TextWrapped("%s", st.accel_msg.c_str());

    ImGui::Separator();  ImGui::TextColored(gui::col().amber, "3. COMPASS");
    ImGui::TextWrapped("Press Start, then turn the drone every way (nose, sides, belly toward north) for about 40 seconds, then Finish.");
    if (st.job != State::Compass) {
        ImGui::BeginDisabled(!can || !idle);
        if (ImGui::Button("Start##m")) { st.job = State::Compass;  st.start = now;  st.mag.clear();  st.sphere = {};  st.mag_msg.clear(); }
        ImGui::EndDisabled();
    } else {
        if (ImGui::Button("Turn it (simulator)##m")) link.sim_pose(2, 0, 0);
        ImGui::SameLine();
        if (ImGui::Button("Finish")) {
            st.sphere = calib::fit_sphere(st.mag);  st.job = State::None;  link.sim_pose(0, 0, 0);
            st.mag_msg = st.sphere.ok ? "offset found (microtesla): " + vec_text(st.sphere.centre) : st.sphere.why;
        }
        ImGui::SameLine();  ImGui::Text("%zu readings, %.0f s", st.mag.size(), now - st.start);
    }
    if (st.sphere.ok) {
        ImGui::BeginDisabled(!can);
        if (ImGui::Button("Send to the drone##m")) { send3(link, "MAG_OFS", st.sphere.centre);  st.mag_msg = "sent";  st.sphere.ok = false; }
        ImGui::EndDisabled();
    }
    if (!st.mag_msg.empty()) ImGui::TextWrapped("%s", st.mag_msg.c_str());

    ImGui::Separator();
    ImGui::BeginDisabled(!ok || vs.armed);
    if (ImGui::Button("Save on the drone")) link.save_params();
    ImGui::SameLine();
    if (ImGui::Button("Remove all calibration")) { send3(link, "INS_GYR_OFF", {0, 0, 0});  send3(link, "INS_ACC_OFF", {0, 0, 0});  send3(link, "INS_ACC_SCL", {1, 1, 1});  send3(link, "MAG_OFS", {0, 0, 0}); }
    ImGui::EndDisabled();
}

}  // namespace calibui
