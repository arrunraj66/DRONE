// mag_sample.h: one compass reading, in the same style as ImuSample and BaroSample.
#pragma once
#include <cstdint>
#include "vec3.h"

struct MagSample {
    uint64_t t_us = 0;       // when this reading arrived (it changes only when a NEW reading arrives)
    Vec3 field_ut;           // magnetic field in the CHIP's own axes, microtesla (raw: mount turn and calibration not applied yet)
    bool valid = false;      // false = no reading yet
};
