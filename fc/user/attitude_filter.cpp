// attitude_filter.cpp: YOUR attitude filter, written as a small Kalman filter. It is called once per control step with the
// gyro, the accelerometer and (when there is one) a compass heading, and it must say which way the drone is pointing.
// Idea: the gyro is smooth but its small constant error (the bias) makes the angle drift, so the angle needs help from
// something that does not drift. A Kalman filter keeps, for each angle, a best guess AND how unsure it is (P), and uses that
// to decide how much of each new measurement to believe. Teaching version: each axis has its own 2-number state (angle, gyro bias).
// Helpers you get: the compass heading (fixes yaw), the GPS tilt fix (the only thing that can see a lean IN FLIGHT: an
// accelerometer on a multicopter feels only the thrust), and the accelerometer, which is only reliable when nothing pushes the drone.
#include <cmath>
#include "user_api.h"

// ---- numbers to change ----
static const double GYRO_NOISE = 0.002;     // how noisy the gyro is: rad/s. Bigger = trust the gyro less, the accelerometer more
static const double BIAS_WALK  = 0.0005;    // how fast the gyro bias may wander: rad/s per square-root-second
static const double ACC_SIGMA  = 0.3;       // how far an accelerometer angle may be off in flight: rad (in a bank it reads level)
static const double ACC_LASTS_S = 2.0;      // how long such an error lasts: s. Readings that are wrong together are NOT independent, so each counts for less.
                                            // Try ACC_SIGMA 0.02 and ACC_LASTS_S 0.01 (a bench test) and then fly a step: the estimate follows the thrust, not the lean
static const double MAG_SIGMA  = 0.05;      // how far a compass heading may be off: rad
static const double ACC_GATE   = 0.25;      // ignore the accelerometer when its length differs from 1 g by more than this fraction
static const double FIX_RATE   = 0.25;      // the flight code turns the GPS speed disagreement into a tilt fix at this rate (1/s): knowing that, the fix can be turned back into an angle error
static const double FIX_SIGMA  = 0.05;      // how far the angle error read from the GPS check may be off: rad
static const double FIX_LASTS_S = 0.1;      // how long such an error lasts: s (see ACC_LASTS_S)

static const double G = 9.80665;
static double ang[3];                       // roll, pitch, yaw (rad)
static double bias[3];                      // gyro bias about x, y, z (rad/s)
static double P[3][2][2];                   // for each angle: uncertainty of (angle, bias)
static bool started;

static double wrap(double a) { return std::remainder(a, 6.283185307179586); }      // into -pi..pi

extern "C" void att_reset() { started = false; }

// One scalar measurement z of angle number i. r = how wrong a measurement may be (variance).
static void correct(int i, double z, double r) {
    double (&p)[2][2] = P[i];
    const double s = p[0][0] + r, k0 = p[0][0] / s, k1 = p[1][0] / s, y = wrap(z - ang[i]);
    ang[i] += k0 * y;
    bias[i] += k1 * y;
    const double p00 = p[0][0], p01 = p[0][1];
    p[0][0] -= k0 * p00;   p[0][1] -= k0 * p01;
    p[1][0] -= k1 * p00;   p[1][1] -= k1 * p01;
}

extern "C" void att_update(const UserAttIn* in, UserAttOut* out) {
    const double an = std::sqrt(in->accel[0] * in->accel[0] + in->accel[1] * in->accel[1] + in->accel[2] * in->accel[2]);
    const bool acc_ok = an > 1e-6 && std::fabs(an - G) < ACC_GATE * G;
    const double acc_roll  = std::atan2(-in->accel[1], -in->accel[2]);
    const double acc_pitch = std::asin(std::fmax(-1.0, std::fmin(1.0, in->accel[0] / (an > 1e-6 ? an : 1.0))));

    if (!started || in->dt <= 0) {                                 // first call: start from what the accelerometer and compass say
        ang[0] = acc_roll;  ang[1] = acc_pitch;  ang[2] = in->heading_valid > 0.5 ? in->heading : 0.0;
        for (int i = 0; i < 3; ++i) { bias[i] = 0;  P[i][0][0] = 0.1 * 0.1;  P[i][1][1] = 0.01 * 0.01;  P[i][0][1] = P[i][1][0] = 0; }
        started = true;
    } else {
        const double dt = in->dt;
        const double p = in->gyro[0] - bias[0], q = in->gyro[1] - bias[1], r = in->gyro[2] - bias[2];   // turning speeds with the bias taken off
        const double sr = std::sin(ang[0]), cr = std::cos(ang[0]), tp = std::tan(ang[1]), cp = std::cos(ang[1]);
        ang[0] += (p + (q * sr + r * cr) * tp) * dt;               // body turning speeds -> speeds of the three angles
        ang[1] += (q * cr - r * sr) * dt;
        ang[2] += ((q * sr + r * cr) / (std::fabs(cp) > 0.05 ? cp : 0.05)) * dt;
        for (int i = 0; i < 3; ++i) {                              // the guess gets less certain: P = F P F' + Q   with F = [[1, -dt], [0, 1]]
            double (&m)[2][2] = P[i];
            const double p00 = m[0][0], p01 = m[0][1], p10 = m[1][0], p11 = m[1][1];
            m[0][0] = p00 - dt * (p01 + p10) + dt * dt * p11 + GYRO_NOISE * GYRO_NOISE * dt;
            m[0][1] = p01 - dt * p11;
            m[1][0] = p10 - dt * p11;
            m[1][1] = p11 + BIAS_WALK * BIAS_WALK * dt;
        }
        // The GPS tilt fix is a small turn about north/east/down that the flight code wants this step. Divided by FIX_RATE * dt it is the angle
        // error the GPS check sees, so it can be used as a measurement like the others: the guess is pulled toward ang + error.
        const double cy = std::cos(ang[2]), sy = std::sin(ang[2]);
        const double err_roll = (in->fix[0] * cy + in->fix[1] * sy) / (FIX_RATE * dt), err_pitch = (-in->fix[0] * sy + in->fix[1] * cy) / (FIX_RATE * dt);
        const double r_fix = FIX_SIGMA * FIX_SIGMA * (FIX_LASTS_S > dt ? FIX_LASTS_S / dt : 1.0);
        correct(0, ang[0] + err_roll, r_fix);  correct(1, ang[1] + err_pitch, r_fix);
        const double r_acc = ACC_SIGMA * ACC_SIGMA * (ACC_LASTS_S > dt ? ACC_LASTS_S / dt : 1.0);     // variance of one reading, counting that errors come in long runs
        if (acc_ok) { correct(0, acc_roll, r_acc);  correct(1, acc_pitch, r_acc); }
        if (in->heading_valid > 0.5) correct(2, in->heading, MAG_SIGMA * MAG_SIGMA);
    }
    ang[0] = wrap(ang[0]);  ang[2] = wrap(ang[2]);
    const double cr = std::cos(ang[0] / 2), sr = std::sin(ang[0] / 2), cp = std::cos(ang[1] / 2), sp = std::sin(ang[1] / 2), cy = std::cos(ang[2] / 2), sy = std::sin(ang[2] / 2);
    out->q[0] = cr * cp * cy + sr * sp * sy;                       // roll, pitch, yaw -> quaternion
    out->q[1] = sr * cp * cy - cr * sp * sy;
    out->q[2] = cr * sp * cy + sr * cp * sy;
    out->q[3] = cr * cp * sy - sr * sp * cy;
}

// Numbers the page can plot: how unsure the filter is about roll, pitch, yaw (degrees, one standard deviation), and the three bias guesses (rad/s).
extern "C" int att_debug(double* o, int max) {
    const double d = 180.0 / 3.14159265358979;
    const double v[6] = {std::sqrt(P[0][0][0]) * d, std::sqrt(P[1][0][0]) * d, std::sqrt(P[2][0][0]) * d, bias[0], bias[1], bias[2]};
    int n = max < 6 ? max : 6;
    for (int i = 0; i < n; ++i) o[i] = v[i];
    return n;
}
