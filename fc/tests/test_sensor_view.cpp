// test_sensor_view: live sensor readings decoded from MAVLink messages (piece M7b). Builds real messages with the MAVLink packers; no window, no wire.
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
    std::printf("-- nothing arrived\n");
    std::vector<MsgStat> v;
    sensorview::Sensors s = sensorview::read(v, 5000000);
    CHECK(!s.imu.have && !s.mag.have && !s.baro.have && !s.gps.have && !s.vib.have && !s.rc.have && !s.have_status, "no messages: nothing is reported as present");
    CHECK(std::string(sensorview::accel_verdict(s.imu)) == "no data" && std::string(sensorview::baro_verdict(s.baro)) == "no data", "and the verdicts say 'no data', not a guess");
    std::printf("-- the inertial sensors\n");
    mavlink_message_t m;
    mavlink_msg_scaled_imu_pack_chan(1, 1, MAVLINK_COMM_3, &m, 1000, 0, 0, -1000, 10, -20, 30, 250, -100, 400, 2150);
    v.push_back(stat_of(m, 4800000));
    s = sensorview::read(v, 5000000);
    CHECK(s.imu.have && s.imu.source == "SCALED_IMU" && std::fabs(s.imu.age_s - 0.2) < 1e-9, "SCALED_IMU is found and its age is 0.2 s");
    CHECK(std::fabs(s.imu.az + 9.80665) < 1e-6 && std::fabs(s.imu.ax) < 1e-9, "-1000 milli-g down is -9.80665 m/s^2");
    CHECK(std::fabs(s.imu.gx - 0.572958) < 1e-5 && std::fabs(s.imu.gy + 1.145916) < 1e-5, "10 and -20 milli-rad/s are 0.573 and -1.146 deg/s");
    CHECK(std::fabs(s.imu.temp_c - 21.5) < 1e-9 && s.imu.temp_ok, "temperature 2150 centi-degrees is 21.5 C");
    CHECK(std::fabs(s.mag.x - 25.0) < 1e-9 && std::fabs(s.mag.z - 40.0) < 1e-9 && std::fabs(s.mag.magnitude() - std::sqrt(625 + 100 + 1600)) < 1e-9, "milli-gauss become microtesla (250 mG = 25 uT) and the strength is 48.2 uT");
    CHECK(std::string(sensorview::accel_verdict(s.imu)).find("near 1 g") != std::string::npos && std::string(sensorview::mag_verdict(s.mag)).find("normal") != std::string::npos, "verdicts: accelerometer plausible, compass in range");
    v.clear();
    mavlink_msg_raw_imu_pack_chan(1, 1, MAVLINK_COMM_3, &m, 1000000, 0, 0, 500, 0, 0, 0, 0, 0, 0, 0, 0);
    v.push_back(stat_of(m, 1000000));
    s = sensorview::read(v, 1000000);
    CHECK(s.imu.have && s.imu.source == "RAW_IMU" && std::fabs(s.imu.az - 4.903325) < 1e-6, "with no SCALED_IMU, RAW_IMU is used (ArduPilot sends it)");
    v.clear();
    mavlink_msg_highres_imu_pack_chan(1, 1, MAVLINK_COMM_3, &m, 1000000, 0.0f, 0.0f, -9.81f, 0.1f, 0.0f, 0.0f, 0.25f, 0.0f, 0.4f, 1000.f, 0.f, 0.f, 25.f, 0xFFFF, 0);
    v.push_back(stat_of(m, 1000000));
    s = sensorview::read(v, 1000000);
    CHECK(s.imu.have && s.imu.source == "HIGHRES_IMU" && std::fabs(s.imu.az + 9.81) < 1e-4 && std::fabs(s.imu.gx - 5.729578) < 1e-3 && std::fabs(s.mag.x - 25.0) < 1e-4, "HIGHRES_IMU is in SI units: m/s^2, rad/s (to deg/s) and gauss (to uT)");
    {   sensorview::Imu bad;  bad.have = true;  bad.az = -3.0;
        CHECK(std::string(sensorview::accel_verdict(bad)).find("not 1 g") != std::string::npos, "an accelerometer reading 0.3 g in total is flagged");
        sensorview::Mag far;  far.have = true;  far.x = 200;
        CHECK(std::string(sensorview::mag_verdict(far)).find("outside") != std::string::npos, "a 200 uT compass is flagged"); }
    std::printf("-- baro, gps, vibration\n");
    v.clear();
    mavlink_msg_scaled_pressure_pack_chan(1, 1, MAVLINK_COMM_3, &m, 1000, 1013.25f, 0.0f, 2000, 0);
    v.push_back(stat_of(m, 900000));
    mavlink_msg_gps_raw_int_pack_chan(1, 1, MAVLINK_COMM_3, &m, 0, 3, 129715987, 775945627, 920000, 120, 200, 0, 0, 11, 0, 0, 0, 0, 0, 0);
    v.push_back(stat_of(m, 900000));
    mavlink_msg_vibration_pack_chan(1, 1, MAVLINK_COMM_3, &m, 0, 12.0f, 45.0f, 5.0f, 0, 2, 0);
    v.push_back(stat_of(m, 900000));
    s = sensorview::read(v, 1000000);
    CHECK(s.baro.have && std::fabs(s.baro.hpa - 1013.25) < 1e-3 && std::fabs(s.baro.temp_c - 20.0) < 1e-9 && std::string(sensorview::baro_verdict(s.baro)).find("believable") != std::string::npos, "pressure 1013.25 hPa and 20.0 C");
    CHECK(s.gps.have && s.gps.fix == 3 && s.gps.sats == 11 && std::fabs(s.gps.hdop - 1.2) < 1e-9 && std::fabs(s.gps.lat - 12.9715987) < 1e-9 && std::fabs(s.gps.alt_m - 920) < 1e-9, "GPS: 3D fix, 11 satellites, hdop 1.2, the position, 920 m");
    CHECK(std::string(sensorview::fix_name(3)) == "3D fix" && std::string(sensorview::fix_name(0)) == "no GPS" && std::string(sensorview::fix_name(9)) == "other", "fix numbers get names");
    CHECK(s.vib.have && std::fabs(s.vib.y - 45.0) < 1e-4 && s.vib.clip[1] == 2 && std::string(sensorview::vib_verdict(s.vib)).find("high") == 0, "vibration: worst axis 45 gives 'high', clipping counted");
    std::printf("-- health bits and the radio\n");
    mavlink_msg_sys_status_pack_chan(1, 1, MAVLINK_COMM_3, &m, 0x20000F, 0x20000F, 0x00000B, 0, 15000, -1, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    v.push_back(stat_of(m, 900000));
    mavlink_msg_rc_channels_pack_chan(1, 1, MAVLINK_COMM_3, &m, 0, 8, 1500, 1100, 1900, 1500, 1000, 2000, 1500, 1500, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 200);
    v.push_back(stat_of(m, 900000));
    s = sensorview::read(v, 1000000);
    CHECK(s.have_status && s.health.size() == 5, "SYS_STATUS: five sensors present (gyro, accelerometer, compass, barometer, attitude estimate)");
    bool gyro_ok = false, baro_bad = true, comp_ok = false;
    for (const auto& h : s.health) { if (std::string(h.name) == "gyro") gyro_ok = h.healthy;  if (std::string(h.name) == "barometer") baro_bad = !h.healthy;  if (std::string(h.name) == "compass") comp_ok = h.healthy; }
    CHECK(gyro_ok && !baro_bad && !comp_ok, "health bits 0b1011: gyro and barometer healthy, the compass (bit 2) is present but NOT healthy");
    CHECK(s.rc.have && s.rc.ch[0] == 1500 && s.rc.ch[1] == 1100 && s.rc.ch[5] == 2000 && s.rc.rssi == 200, "radio: channel 1 is 1500, channel 2 is 1100, channel 6 is 2000, rssi 200");
    std::printf("-- the newest copy wins\n");
    v.clear();
    mavlink_msg_scaled_pressure_pack_chan(1, 1, MAVLINK_COMM_3, &m, 1, 900.0f, 0, 0, 0);   MsgStat a = stat_of(m, 100);  a.compid = 1;
    mavlink_msg_scaled_pressure_pack_chan(1, 1, MAVLINK_COMM_3, &m, 2, 1000.0f, 0, 0, 0);  MsgStat b = stat_of(m, 500);  b.compid = 2;
    v.push_back(a);  v.push_back(b);
    CHECK(std::fabs(sensorview::read(v, 600).baro.hpa - 1000.0) < 1e-3, "two senders of the same message: the more recent one is shown");
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
