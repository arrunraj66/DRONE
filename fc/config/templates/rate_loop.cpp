// rate_loop.cpp: YOUR rate loop. It is called once per control step. It turns "how fast I want to turn" and
// "how fast the gyro says I am turning" into a push on the motors. This starting version does exactly what the
// built-in loop does: a P part plus a capped I part. Change anything, press BUILD, and fly it.
#include "user_api.h"

// ---- numbers to change (index 0 = roll, 1 = pitch, 2 = yaw) ----
static const double P[3] = {0.03, 0.03, 0.20};   // push per rad/s of gap
static const double I[3] = {0.06, 0.06, 0.20};   // extra push for a gap that lasts: push per (rad/s x second)
static const double I_LIMIT = 0.10;              // the I part may never push by more than this

static double integ[3];                          // the I part, remembered between calls

extern "C" void rate_reset() {                   // called when the drone arms or you press BUILD
    for (int i = 0; i < 3; ++i) integ[i] = 0;
}

extern "C" void rate_update(const UserRateIn* in, UserRateOut* out) {
    for (int i = 0; i < 3; ++i) {
        const double gap = in->target[i] - in->gyro[i];       // wanted turning rate minus real turning rate
        double v = integ[i] + I[i] * gap * in->dt;            // the I part grows while the gap lasts
        if (v >  I_LIMIT) v =  I_LIMIT;                       // ...but is capped
        if (v < -I_LIMIT) v = -I_LIMIT;
        integ[i] = v;
        out->push[i] = P[i] * gap + integ[i];                 // push = P part + I part
    }
}
