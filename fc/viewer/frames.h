// frames.h: convert between the drone's world (NED) and the viewer's axes.
// Drone world NED: x north, y east, z DOWN.   Viewer: x east (right), y up, z toward you (north is -z).
#pragma once
#include "vec3.h"

struct GlPoint { float x, y, z; };

inline GlPoint ned_to_gl(Vec3 v) {
    return {(float)v.y,       // viewer x (right)  = east
            (float)-v.z,      // viewer y (up)     = minus down
            (float)-v.x};     // viewer z (toward you) = minus north
}
