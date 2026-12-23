// test_sensor_multi: three IMUs, their agreement, the tilt felt from gravity, and the graph trace (piece M7c). Real MAVLink messages; no window.
#include <cmath>
#include <cstdio>
#include <string>
#include "sensor_view.h"
#include "check.h"

static MsgStat stat_of(const mavlink_message_t& m, uint64_t last_us) {
    MsgStat s;  s.id = m.msgid;  s.sysid = m.sysid;  s.compid = m.compid;  s.count = 1;  s.last_us = last_us;  s.len = m.len;
    const uint8_t* p = (const uint8_t*)_MAV_PAYLOAD(&m);  s.payload.assign(p, p + m.len);  return s;
}

int main() {
    std::printf("-- three IMUs and barometers\n");
    std::vector<MsgStat> v;  mavlink_message_t m;
    mavlink_msg_scaled_imu_pack_chan(1, 1, MAVLINK_COMM_3, &m, 1, 10, -20, -1000, 1, 2, 3, 250, 0, 400, 3000);   v.push_back(stat_of(m, 1000000));
    mavlink_msg_scaled_imu2_pack_chan(1, 1, MAVLINK_COMM_3, &m, 1, 12, -22, -1005, 1, 2, 3, 255, 0, 395, 3100);  v.push_back(stat_of(m, 1000000));
    mavlink_msg_scaled_imu3_pack_chan(1, 1, MAVLINK_COMM_3, &m, 1, 8, -18, -995, 1, 2, 3, 245, 0, 405, 3200);    v.push_back(stat_of(m, 990000));
    mavlink_msg_scaled_pressure_pack_chan(1, 1, MAVLINK_COMM_3, &m, 1, 1013.0f, 0, 2000, 0);   v.push_back(stat_of(m, 1000000));
    mavlink_msg_scaled_pressure2_pack_chan(1, 1, MAVLINK_COMM_3, &m, 1, 1013.4f, 0, 2100, 0);  v.push_back(stat_of(m, 1000000));
    sensorview::Sensors s = sensorview::read(v, 1000000);
    CHECK(sensorview::count_have(s.imus) == 3 && s.imus[0].source == "SCALED_IMU" && s.imus[1].source == "SCALED_IMU2" && s.imus[2].source == "SCALED_IMU3", "all three IMUs are found, each with its own source name");
    CHECK(std::fabs(s.imus[1].az + 1005 * 9.80665 / 1000) < 1e-6 && std::fabs(s.imus[2].az + 995 * 9.80665 / 1000) < 1e-6, "each IMU has its own numbers (IMU 2 reads -1005 mg, IMU 3 reads -995 mg)");
    CHECK(std::fabs(s.imus[2].age_s - 0.01) < 1e-9, "each IMU has its own age (IMU 3 arrived 10 ms before the others)");
    CHECK(s.imus[0].have && std::fabs(s.imus[0].ax - s.imu.ax) < 1e-12 && s.mags[1].have && std::fabs(s.mags[1].x - 25.5) < 1e-9, "index 0 is the same as the single-IMU fields; each IMU has its own compass reading");
    CHECK(s.imus[0].stamp_us == 1000000 && s.imus[2].stamp_us == 990000 && s.baros[0].stamp_us == 1000000 && !s.baros[2].have && s.baros[2].stamp_us == 0, "each reading carries the exact time its message arrived (the graphs add a point when it changes)");
    CHECK(s.baros[0].have && s.baros[1].have && !s.baros[2].have && std::fabs(s.baros[1].hpa - 1013.4) < 1e-3, "two barometers found, the third absent");
    CHECK(std::fabs(sensorview::baro_gap(s.baros) - 0.4) < 1e-3, "the two barometers differ by 0.4 hPa");
    std::printf("-- agreement\n");
    sensorview::Agreement a = sensorview::agreement(s.imus);
    CHECK(a.n == 3 && a.agree && a.accel_gap < 0.2 && a.gyro_gap < 1e-9, "three IMUs within 0.1 m/s^2 of each other agree");
    CHECK(std::string(sensorview::agreement_text(a)) == "the IMUs agree", "and the page says so");
    s.imus[1].gx = 40.0;
    a = sensorview::agreement(s.imus);
    CHECK(!a.agree && a.gyro_gap > 39.0 && std::string(sensorview::agreement_text(a)).find("DISAGREE") != std::string::npos, "one gyro reading 40 deg/s off makes them disagree");
    sensorview::Imu one[3];  one[0].have = true;
    CHECK(sensorview::agreement(one).n == 1 && std::string(sensorview::agreement_text(sensorview::agreement(one))).find("only one") != std::string::npos, "one IMU alone: nothing to compare, said plainly");
    std::printf("-- tilt from gravity\n");
    double roll, pitch;
    sensorview::Imu lvl;  lvl.have = true;  lvl.az = -9.80665;
    sensorview::tilt_deg(lvl, roll, pitch);
    CHECK(std::fabs(roll) < 1e-9 && std::fabs(pitch) < 1e-9, "level: roll 0 and pitch 0");
    sensorview::Imu rolled;  rolled.have = true;  rolled.ay = -9.80665 * std::sin(0.2);  rolled.az = -9.80665 * std::cos(0.2);          // rolled right by 0.2 rad
    sensorview::tilt_deg(rolled, roll, pitch);
    CHECK(std::fabs(roll - 11.4592) < 1e-3 && std::fabs(pitch) < 1e-9, "rolled right 0.2 rad (11.46 deg): roll +11.46, pitch 0");
    sensorview::Imu pitched;  pitched.have = true;  pitched.ax = 9.80665 * std::sin(0.1);  pitched.az = -9.80665 * std::cos(0.1);        // nose up 0.1 rad
    sensorview::tilt_deg(pitched, roll, pitch);
    CHECK(std::fabs(pitch - 5.7296) < 1e-3 && std::fabs(roll) < 1e-9, "nose up 0.1 rad (5.73 deg): pitch +5.73, roll 0");
    std::printf("-- the graph trace\n");
    sensorview::Trace t;  t.window_s = 10.0;
    const double vals[6] = {1, 2, 3, 4, 5, 6};
    CHECK(t.add(100.0, 111, vals) && !t.add(100.05, 111, vals) && t.add(100.1, 222, vals) && t.t.size() == 2, "a sample is added only when a new message arrived (the stamp changed)");
    for (int k = 0; k < 200; ++k) t.add(101.0 + k * 0.1, 1000 + (uint64_t)k, vals);                       // 20 more seconds
    CHECK(t.t.front() >= t.t.back() - 10.0 - 1e-9 && t.t.size() > 90 && t.t.size() < 105, "only the last 10 seconds are kept (about 100 samples)");
    CHECK(t.v[0].size() == t.t.size() && t.v[5].size() == t.t.size() && t.v[3].back() == 4, "all six value lists stay the same length as the times");
    t.clear();
    CHECK(t.t.empty() && t.v[0].empty() && t.add(1.0, 111, vals), "clear empties it and forgets the last stamp");
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
