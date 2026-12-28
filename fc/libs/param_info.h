// param_info.h: a plain-words description of every number the ground station may change (piece M5): its group, unit, allowed range
// and what it does. The ground station has no copy of the flight code, so the ranges are repeated here; tests/test_param_info.cpp
// checks that every number in link/param_table.h has an entry here with the SAME range, so the two cannot drift apart.
#pragma once
#include <cctype>
#include <cstring>
#include <string>

namespace parinfo {

struct Info { const char* name;  const char* group;  const char* unit;  double lo, hi;  const char* text; };

inline const Info* table(int& count) {
    static const Info T[] = {
        {"ATT_RLL_P",    "Angle loop", "1/s", 0.5, 15,  "How hard the roll angle error (how far it is tilted sideways from where you want it) becomes a roll turning-rate request. Higher: snappier, too high: wobbles."},
        {"ATT_PIT_P",    "Angle loop", "1/s", 0.5, 15,  "The same for pitch (nose up or down)."},
        {"ATT_YAW_P",    "Angle loop", "1/s", 0.2, 10,  "The same for yaw (turning to face a direction). Yaw is the weakest axis, so this is lower."},
        {"RATE_RLL_P",   "Rate loop",  "",    0, 0.5,   "Roll rate loop, P part: motor push per rad/s of turning-rate error. The main stiffness of the drone. Too high: a fast buzz."},
        {"RATE_RLL_I",   "Rate loop",  "",    0, 1.0,   "Roll rate loop, I part: slowly removes a steady lean (for example a heavier side). Too high: slow swaying."},
        {"RATE_PIT_P",   "Rate loop",  "",    0, 0.5,   "Pitch rate loop, P part (see RATE_RLL_P)."},
        {"RATE_PIT_I",   "Rate loop",  "",    0, 1.0,   "Pitch rate loop, I part (see RATE_RLL_I)."},
        {"RATE_YAW_P",   "Rate loop",  "",    0, 1.0,   "Yaw rate loop, P part."},
        {"RATE_YAW_I",   "Rate loop",  "",    0, 1.0,   "Yaw rate loop, I part."},
        {"HGT_P",        "Height",     "1/s", 0.1, 3,   "How hard a height error (m) becomes a climb-speed request (m/s)."},
        {"CLB_UP_MAX",   "Height",     "m/s", 0.5, 8,   "The fastest climb it may ask for."},
        {"CLB_DN_MAX",   "Height",     "m/s", 0.3, 4,   "The fastest descent it may ask for (keep it lower than the climb: falling fast is dangerous)."},
        {"CLB_P",        "Height",     "",    0.005, 0.3, "Climb-speed loop, P part: throttle change per m/s of climb-speed error."},
        {"CLB_I",        "Height",     "",    0, 0.5,   "Climb-speed loop, I part: learns the throttle needed to hover (a heavier battery or payload)."},
        {"TKOF_CLIMB",   "Height",     "m/s", 0.3, 5,   "How briskly it leaves the ground on take-off."},
        {"LAND_CLIMB",   "Height",     "m/s", 0.2, 2,   "How fast it comes down at the end of a landing."},
        {"HOVER_THR",    "Height",     "",    0.05, 0.95, "The throttle (0 to 1) that holds the drone in the air. Worked out from vehicle.cfg at every start; changing it here lasts until the next start."},
        {"HOR_P",        "Position",   "1/s", 0.1, 3,   "How hard a position error (m) becomes a speed request (m/s)."},
        {"SPD_MAX",      "Position",   "m/s", 0.5, 15,  "The fastest sideways speed it may ask for."},
        {"VEL_P",        "Position",   "",    0.2, 6,   "Speed loop, P part: how much it leans per m/s of speed error."},
        {"VEL_I",        "Position",   "",    0, 2,     "Speed loop, I part: leans against a steady wind."},
        {"TILT_MAX",     "Position",   "rad", 0.1, 0.6, "The most it may lean for sideways flight (0.35 rad is about 20 degrees)."},
        {"WP_RADIUS",    "Position",   "m",   0.5, 20,  "A mission point counts as reached inside this distance."},
        {"ARM_CHECK",    "Safety",     "0/1", 0, 1,     "1: arming is refused unless the checks pass (GPS, barometer, battery). 0: no checks. Leave it at 1."},
        {"GPS_FS_S",     "Safety",     "s",   0, 120,   "Seconds without a good GPS before the failsafe acts. 0 turns it off."},
        {"BATT_LOW_PCT", "Safety",     "%",   0, 100,   "The link warns when the battery is below this."},
        {"BATT_CRIT_PCT","Safety",     "%",   0, 50,    "Below this the drone lands by itself."},
        {"LINK_FS_S",    "Safety",     "s",   0, 60,    "Seconds without a ground-station heartbeat before the link failsafe acts. 0 turns it off."},
        {"FENCE_RADIUS", "Safety",     "m",   0, 5000,  "Flying farther than this from home is stopped. 0 turns it off."},
        {"FENCE_ALT",    "Safety",     "m",   0, 500,   "Flying higher than this is stopped. 0 turns it off."},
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
    count = (int)(sizeof T / sizeof T[0]);
    return T;
}

inline const Info* find(const std::string& name) {
    int n;  const Info* t = table(n);
    for (int i = 0; i < n; ++i) if (name == t[i].name) return &t[i];
    return nullptr;
}

inline std::string lower(std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c);  return s; }

// Every word of the query must appear somewhere in the name, group or description (capitals do not matter). An empty query matches all.
inline bool matches(const std::string& query, const std::string& name) {
    const Info* in = find(name);
    const std::string hay = lower(name + " " + (in ? std::string(in->group) + " " + in->text : std::string()));
    size_t i = 0;
    while (i < query.size()) {
        while (i < query.size() && std::isspace((unsigned char)query[i])) ++i;
        size_t j = i;  while (j < query.size() && !std::isspace((unsigned char)query[j])) ++j;
        if (j > i && hay.find(lower(query.substr(i, j - i))) == std::string::npos) return false;
        i = j;
    }
    return true;
}

}  // namespace parinfo
