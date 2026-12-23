# sens01.py: piece M7b, drone side and link side.
#  link/mav_vehicle.h/.cpp: the drone also sends SCALED_IMU, SCALED_PRESSURE and GPS_RAW_INT (5 per second), from its sensors.
#  link/mav_gcs.h/.cpp: the ground station remembers which autopilot it talks to and, for a board that is not ours (ArduPilot), asks it for the
#  sensor messages (MAV_CMD_SET_MESSAGE_INTERVAL and the older REQUEST_DATA_STREAM). Also callable by a button: GcsLink::request_sensor_streams().
# Checks first; changes nothing if an anchor is missing or appears twice.
import shutil, sys
files = {"vh": "link/mav_vehicle.h", "vc": "link/mav_vehicle.cpp", "gh": "link/mav_gcs.h", "gc": "link/mav_gcs.cpp"}
t = {k: open(p).read() for k, p in files.items()}
if "request_sensor_streams" in t["gh"]:
    print("already patched"); sys.exit(0)
E = {
 "vh": [("next_home_ = 0, next_tgt_ = 0;", "next_home_ = 0, next_tgt_ = 0, next_sens_ = 0;")],
 "vc": [("    if (flight.nav().ready() && now >= next_home_) {",
         "    if (now >= next_sens_) {                                         // raw sensor readings, 5 per second (the SETUP page shows them)\n"
         "        next_sens_ = now + 200000;\n"
         "        const ImuSample im = hal.read_imu();  const BaroSample bs = hal.read_baro();  const MagSample mg = hal.read_mag();  const GpsSample gp = hal.read_gps();\n"
         "        auto mg_of = [](double ms2) { return (int16_t)std::lround(ms2 / 9.80665 * 1000.0); };              // m/s^2 to milli-g\n"
         "        auto mr_of = [](double rad) { return (int16_t)std::lround(rad * 1000.0); };                         // rad/s to milli-rad/s\n"
         "        auto mt_of = [](double ut) { return (int16_t)std::lround(ut * 10.0); };                             // microtesla to milli-gauss\n"
         "        mavlink_msg_scaled_imu_pack_chan(sys, COMP, CHAN, &m, ms, mg_of(im.accel.x), mg_of(im.accel.y), mg_of(im.accel.z),\n"
         "                                         mr_of(im.gyro.x), mr_of(im.gyro.y), mr_of(im.gyro.z), mt_of(mg.field_ut.x), mt_of(mg.field_ut.y), mt_of(mg.field_ut.z), 0);\n"
         "        out(m);\n"
         "        if (bs.valid) { mavlink_msg_scaled_pressure_pack_chan(sys, COMP, CHAN, &m, ms, (float)(bs.pressure_pa / 100.0), 0.0f, 0, 0);  out(m); }\n"
         "        mavlink_msg_gps_raw_int_pack_chan(sys, COMP, CHAN, &m, (uint64_t)now, (uint8_t)(gp.valid ? gp.fix_type : 0), (int32_t)std::lround(gp.lat_deg * 1e7), (int32_t)std::lround(gp.lon_deg * 1e7),\n"
         "                                          (int32_t)std::lround(gp.alt_m * 1000), UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX, (uint8_t)gp.satellites, 0, 0, 0, 0, 0, 0);\n"
         "        out(m);\n"
         "    }\n"
         "    if (flight.nav().ready() && now >= next_home_) {")],
 "gh": [("    void request_params();", "    void request_sensor_streams();                       // ask the board to send IMU, pressure, GPS, vibration and radio messages (done by itself for a board that is not ours)\n    void request_params();"),
        ("    long bad_ = 0;\n", "    long bad_ = 0;\n    bool streams_asked_ = false;\n")],
 "gc": [("void GcsLink::command(int cmd, float p1, float p2, float p7) {",
         "void GcsLink::request_sensor_streams() {\n"
         "    const uint8_t tsys = (uint8_t)(st_.sysid ? st_.sysid : 1);\n"
         "    mavlink_message_t m;\n"
         "    static const int ids[] = {1, 24, 26, 27, 29, 33, 65, 74, 241};            // SYS_STATUS, GPS_RAW_INT, SCALED_IMU, RAW_IMU, SCALED_PRESSURE, GLOBAL_POSITION_INT, RC_CHANNELS, VFR_HUD, VIBRATION\n"
         "    for (int id : ids) {\n"
         "        mavlink_msg_command_long_pack_chan(MY_SYS, MY_COMP, CHAN, &m, tsys, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_SET_MESSAGE_INTERVAL, 0, (float)id, 200000.f, 0, 0, 0, 0, 0);\n"
         "        send_msg(&m);\n"
         "    }\n"
         "    mavlink_msg_request_data_stream_pack_chan(MY_SYS, MY_COMP, CHAN, &m, tsys, MAV_COMP_ID_AUTOPILOT1, MAV_DATA_STREAM_ALL, 5, 1);     // older firmware\n"
         "    send_msg(&m);\n"
         "}\n\nvoid GcsLink::command(int cmd, float p1, float p2, float p7) {"),
        ("                st_.seen = true;  st_.last_heartbeat_us = now_us;  st_.sysid = m.sysid;\n",
         "                if (!(st_.seen && now_us - st_.last_heartbeat_us < 3000000)) streams_asked_ = false;      // the link was down: ask again\n"
         "                st_.seen = true;  st_.last_heartbeat_us = now_us;  st_.sysid = m.sysid;\n"
         "                if (h.autopilot != MAV_AUTOPILOT_GENERIC && !streams_asked_) { streams_asked_ = true;  request_sensor_streams(); }       // a board that is not ours (ArduPilot) sends only what it is asked for\n")],
}
for k, edits in E.items():
    for a, b in edits:
        if t[k].count(a) != 1:
            print("anchor not found exactly once in " + files[k] + ":\n  " + a.strip()[:70] + "\nnothing changed"); sys.exit(1)
for k, p in files.items(): shutil.copy(p, p + ".bak_sens01")
for k, edits in E.items():
    for a, b in edits: t[k] = t[k].replace(a, b)
    open(files[k], "w").write(t[k])
print("patched the four link files")
