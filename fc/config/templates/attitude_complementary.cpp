// attitude_complementary.cpp: the simplest attitude filter that works: a complementary filter. The gyro is added up for the
// quick changes, and the angle is pulled gently toward what the accelerometer (and compass) say, so the drift cannot grow.
// No uncertainty is tracked: compare it with the Kalman version in attitude_filter.cpp.
#include <cmath>
#include "user_api.h"

// ---- numbers to change ----
static const double TILT_GAIN = 0.05;       // 1/s. How hard the accelerometer pulls roll and pitch toward what it sees. LOW on purpose: in flight the accelerometer
                                            // only feels the thrust, so a strong pull drags the estimate toward level. Try 2.0 and fly a step.
static const double FIX_LEARN = 0.1;        // the GPS tilt fix is applied in full; this fraction of it is also learned as gyro bias
static const double YAW_GAIN  = 0.5;        // 1/s. The same for the compass heading
static const double ACC_GATE  = 0.25;       // ignore the accelerometer when its length differs from 1 g by more than this fraction

static const double G = 9.80665;
static double ang[3];                       // roll, pitch, yaw (rad)
static double bias[3];                      // learned gyro offsets (rad/s)
static bool started;

static double wrap(double a) { return std::remainder(a, 6.283185307179586); }

extern "C" void att_reset() { started = false;  bias[0] = bias[1] = bias[2] = 0; }

extern "C" void att_update(const UserAttIn* in, UserAttOut* out) {
    const double an = std::sqrt(in->accel[0] * in->accel[0] + in->accel[1] * in->accel[1] + in->accel[2] * in->accel[2]);
    const bool acc_ok = an > 1e-6 && std::fabs(an - G) < ACC_GATE * G;
    const double acc_roll  = std::atan2(-in->accel[1], -in->accel[2]);
    const double acc_pitch = std::asin(std::fmax(-1.0, std::fmin(1.0, in->accel[0] / (an > 1e-6 ? an : 1.0))));
    if (!started || in->dt <= 0) {
        ang[0] = acc_roll;  ang[1] = acc_pitch;  ang[2] = in->heading_valid > 0.5 ? in->heading : 0.0;
        started = true;
    } else {
        const double dt = in->dt, p = in->gyro[0] - bias[0], q = in->gyro[1] - bias[1], r = in->gyro[2] - bias[2];
        const double sr = std::sin(ang[0]), cr = std::cos(ang[0]), tp = std::tan(ang[1]), cp = std::cos(ang[1]);
        ang[0] += (p + (q * sr + r * cr) * tp) * dt;
        ang[1] += (q * cr - r * sr) * dt;
        ang[2] += ((q * sr + r * cr) / (std::fabs(cp) > 0.05 ? cp : 0.05)) * dt;
        const double cy = std::cos(ang[2]), sy = std::sin(ang[2]);
        const double d[3] = {in->fix[0] * cy + in->fix[1] * sy, -in->fix[0] * sy + in->fix[1] * cy, in->fix[2]};     // the GPS tilt fix, as a change of roll, pitch, yaw
        for (int i = 0; i < 3; ++i) { ang[i] += d[i];  bias[i] -= FIX_LEARN * d[i]; }
        if (acc_ok) { ang[0] += TILT_GAIN * wrap(acc_roll - ang[0]) * dt;  ang[1] += TILT_GAIN * (acc_pitch - ang[1]) * dt; }
        if (in->heading_valid > 0.5) ang[2] += YAW_GAIN * wrap(in->heading - ang[2]) * dt;
    }
    ang[0] = wrap(ang[0]);  ang[2] = wrap(ang[2]);
    const double cr = std::cos(ang[0] / 2), sr = std::sin(ang[0] / 2), cp = std::cos(ang[1] / 2), sp = std::sin(ang[1] / 2), cy = std::cos(ang[2] / 2), sy = std::sin(ang[2] / 2);
    out->q[0] = cr * cp * cy + sr * sp * sy;
    out->q[1] = sr * cp * cy - cr * sp * sy;
    out->q[2] = cr * sp * cy + sr * cp * sy;
    out->q[3] = cr * cp * sy - sr * sp * cy;
}
