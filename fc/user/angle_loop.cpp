// angle_loop.cpp: YOUR angle loop. It is called once per control step. It turns "how far am I from where I want to
// point" into "how fast should I turn". This starting version does exactly what the built-in loop does: a P gain
// and a speed limit. Change anything, press BUILD, and fly it.
#include "user_api.h"

// ---- numbers to change (index 0 = roll, 1 = pitch, 2 = yaw) ----
static const double P[3]       = {5.0, 5.0, 2.0};     // wanted turning rate (rad/s) per radian of error
static const double MAX_RATE[3] = {3.5, 3.5, 1.5};    // the fastest turning rate ever asked for (rad/s)

extern "C" void angle_reset() {}                      // nothing is remembered in this version

extern "C" void angle_update(const UserAngleIn* in, UserAngleOut* out) {
    for (int i = 0; i < 3; ++i) {
        double v = P[i] * in->error[i];               // bigger error = faster turn
        if (v >  MAX_RATE[i]) v =  MAX_RATE[i];       // ...but never above the limit
        if (v < -MAX_RATE[i]) v = -MAX_RATE[i];
        out->rate[i] = v;
    }
}
