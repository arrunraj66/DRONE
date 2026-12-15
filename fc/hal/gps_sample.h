// gps_sample.h: one GPS fix, in the same style as ImuSample, BaroSample and MagSample.
#pragma once
#include <cstdint>
#include "vec3.h"

struct GpsSample {
    uint64_t t_us = 0;       // when this fix arrived (it changes only when a NEW fix arrives)
    double lat_deg = 0;      // latitude, degrees, north positive
    double lon_deg = 0;      // longitude, degrees, east positive
    double alt_m = 0;        // height above sea level, metres
    Vec3   vel_ned;          // speed over the ground and vertical, m/s, world axes (north, east, down)
    int    fix_type = 0;     // 0 = no fix (the numbers above mean nothing), 3 = 3D fix
    int    satellites = 0;
    bool   valid = false;    // false = no message from the receiver yet
};
