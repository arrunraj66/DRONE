// param_table.h: the numbers a ground station may read and change while the drone is running (piece 39).
// Each has a short name (MAVLink allows 16 characters), the place it lives in Params, and the range it may be set to.
// A value outside its range is refused: a typo at the ground station must not be able to wreck the drone.
#pragma once
#include <cmath>
#include <cstdio>
#include <cstring>
#ifndef FC_NO_FILES                  // the board has no files: it leaves out saving and loading
#include <fstream>
#endif
#include <string>
#include "flight.h"

struct ParamDef {
    const char* name;
    double* (*ref)(Params&);        // where in Params the number lives
    double lo, hi;                  // allowed range
};

inline const ParamDef* param_table(int& count) {
    static const ParamDef T[] = {
        {"ATT_RLL_P",   [](Params& p) { return &p.att.roll_angle_p;     }, 0.5, 15},
        {"ATT_PIT_P",   [](Params& p) { return &p.att.pitch_angle_p;    }, 0.5, 15},
        {"ATT_YAW_P",   [](Params& p) { return &p.att.yaw_angle_p;      }, 0.2, 10},
        {"RATE_RLL_P",  [](Params& p) { return &p.rate.roll_rate_p;     }, 0, 0.5},
        {"RATE_RLL_I",  [](Params& p) { return &p.rate.roll_rate_i;     }, 0, 1.0},
        {"RATE_PIT_P",  [](Params& p) { return &p.rate.pitch_rate_p;    }, 0, 0.5},
        {"RATE_PIT_I",  [](Params& p) { return &p.rate.pitch_rate_i;    }, 0, 1.0},
        {"RATE_YAW_P",  [](Params& p) { return &p.rate.yaw_rate_p;      }, 0, 1.0},
        {"RATE_YAW_I",  [](Params& p) { return &p.rate.yaw_rate_i;      }, 0, 1.0},
        {"HGT_P",       [](Params& p) { return &p.height.height_p;      }, 0.1, 3},
        {"CLB_UP_MAX",  [](Params& p) { return &p.height.climb_up_max;  }, 0.5, 8},
        {"CLB_DN_MAX",  [](Params& p) { return &p.height.climb_down_max;}, 0.3, 4},
        {"CLB_P",       [](Params& p) { return &p.height.climb_p;       }, 0.005, 0.3},
        {"CLB_I",       [](Params& p) { return &p.height.climb_i;       }, 0, 0.5},
        {"TKOF_CLIMB",  [](Params& p) { return &p.takeoff_climb;        }, 0.3, 5},
        {"LAND_CLIMB",  [](Params& p) { return &p.land_climb;           }, 0.2, 2},
        {"HOR_P",       [](Params& p) { return &p.pos.pos_p;            }, 0.1, 3},
        {"SPD_MAX",     [](Params& p) { return &p.pos.speed_max;        }, 0.5, 15},
        {"VEL_P",       [](Params& p) { return &p.pos.vel_p;            }, 0.2, 6},
        {"VEL_I",       [](Params& p) { return &p.pos.vel_i;            }, 0, 2},
        {"TILT_MAX",    [](Params& p) { return &p.pos.tilt_max;         }, 0.1, 0.6},
        {"WP_RADIUS",   [](Params& p) { return &p.wp_radius;            }, 0.5, 20},
        {"ARM_CHECK",   [](Params& p) { return &p.arm_check;            }, 0, 1},
        {"GPS_FS_S",    [](Params& p) { return &p.gps_fs_s;             }, 0, 120},
        {"BATT_LOW_PCT",  [](Params& p) { return &p.batt_low_pct;       }, 0, 100},
        {"BATT_CRIT_PCT", [](Params& p) { return &p.batt_crit_pct;      }, 0, 50},
        {"LINK_FS_S",   [](Params& p) { return &p.link_fs_s;            }, 0, 60},
        {"FENCE_RADIUS", [](Params& p) { return &p.fence_radius;        }, 0, 5000},
        {"FENCE_ALT",   [](Params& p) { return &p.fence_alt;            }, 0, 500},
        {"HOVER_THR",   [](Params& p) { return &p.hover_throttle;       }, 0.05, 0.95},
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
    count = (int)(sizeof T / sizeof T[0]);
    return T;
}
inline int param_find(const char* name) {                 // index of a name, or -1
    int n;  const ParamDef* t = param_table(n);
    for (int i = 0; i < n; ++i) if (std::strncmp(t[i].name, name, 16) == 0) return i;
    return -1;
}
// MAVLink carries a number as a 32-bit float, so the drone keeps exactly what it sent: no value ever differs by a rounding step.
inline double param_round(double v) { return (double)(float)v; }

#ifdef FC_NO_FILES
inline bool params_save(const Params&, const std::string&) { return false; }
#else
// Saved as plain "NAME = value" lines in config/flight_params.cfg, next to your other config files.
// HOVER_THR is deliberately NOT saved: it is worked out from vehicle.cfg at every start, and a stale saved copy
// would silently override it the day you change the drone's mass. It can still be changed live.
inline bool params_save(const Params& p, const std::string& path) {
    std::ofstream f(path);
    if (!f) return false;
    f << "# flight_params.cfg: numbers changed from the ground station and saved. Read when the flight code starts.\n";
    int n;  const ParamDef* t = param_table(n);
    Params copy = p;
    for (int i = 0; i < n; ++i) {
        if (std::strcmp(t[i].name, "HOVER_THR") == 0) continue;
        char line[96];  std::snprintf(line, sizeof line, "%s = %.9g\n", t[i].name, *t[i].ref(copy));  f << line;
    }
    return (bool)f;
}
// Reads the file if it exists. Returns how many numbers it applied. Unknown names and out-of-range numbers are skipped.
inline int params_load(Params& p, const std::string& path) {
    std::ifstream f(path);
    if (!f) return 0;
    int n;  const ParamDef* t = param_table(n);  int applied = 0;  std::string line;
    while (std::getline(f, line)) {
        const auto h = line.find('#');  if (h != std::string::npos) line.erase(h);
        const auto eq = line.find('=');  if (eq == std::string::npos) continue;
        std::string k = line.substr(0, eq);  while (!k.empty() && (k.back() == ' ' || k.back() == '\t')) k.pop_back();
        while (!k.empty() && (k.front() == ' ' || k.front() == '\t')) k.erase(k.begin());
        const int i = param_find(k.c_str());  if (i < 0 || std::strcmp(t[i].name, "HOVER_THR") == 0) continue;
        const double v = param_round(std::atof(line.c_str() + eq + 1));
        if (!std::isfinite(v) || v < t[i].lo || v > t[i].hi) continue;
        *t[i].ref(p) = v;  ++applied;
    }
    return applied;
}
#endif  // FC_NO_FILES
