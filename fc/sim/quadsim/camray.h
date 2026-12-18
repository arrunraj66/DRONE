// camray.h: which spot on the ground is under a pixel? (piece 53). The viewer's camera (GL axes: x east, y up, z = -north) sits at (cx, cy, cz),
// turned by `yaw` degrees (+ = left) and `pitch` degrees (+ = up), with a vertical field of view `fov` and the window shape `aspect` = width/height.
// ndc_x, ndc_y are the pixel as -1..1 (x to the right, y up). The same maths as the glRotate/glFrustum calls, run backwards.
#pragma once
#include <cmath>

constexpr double CAMRAY_PI = 3.14159265358979323846;

// the ground point (north, east) under the pixel; false when the pixel looks at the sky (or straight along the ground)
inline bool ground_point(double cx, double cy, double cz, double yaw, double pitch, double fov, double aspect, double ndc_x, double ndc_y,
                         double* north, double* east) {
    const double t = std::tan(fov * CAMRAY_PI / 360.0);
    double x = ndc_x * t * aspect, y = ndc_y * t, z = -1;           // the ray in camera axes: forward is -z
    const double ap = pitch * CAMRAY_PI / 180.0, ay = yaw * CAMRAY_PI / 180.0;
    const double y1 = y * std::cos(ap) - z * std::sin(ap), z1 = y * std::sin(ap) + z * std::cos(ap);        // pitch about x
    const double x2 = x * std::cos(ay) + z1 * std::sin(ay), z2 = -x * std::sin(ay) + z1 * std::cos(ay);     // yaw about y
    if (y1 >= -1e-9) return false;                                   // not heading down: never reaches the ground
    const double s = -cy / y1;                                       // how far along the ray until y = 0
    if (s <= 0) return false;
    *east = cx + s * x2;
    *north = -(cz + s * z2);
    return true;
}

// the other way round: where on the screen is the ground point (north, east)? false when it is behind the camera
inline bool ground_to_ndc(double cx, double cy, double cz, double yaw, double pitch, double fov, double aspect, double north, double east,
                          double* ndc_x, double* ndc_y) {
    const double t = std::tan(fov * CAMRAY_PI / 360.0);
    const double dx = east - cx, dy = -cy, dz = -north - cz;
    const double ap = -pitch * CAMRAY_PI / 180.0, ay = -yaw * CAMRAY_PI / 180.0;
    const double x1 = dx * std::cos(ay) + dz * std::sin(ay), z1 = -dx * std::sin(ay) + dz * std::cos(ay);    // undo yaw
    const double y2 = dy * std::cos(ap) - z1 * std::sin(ap), z2 = dy * std::sin(ap) + z1 * std::cos(ap);     // undo pitch
    if (z2 >= -1e-9) return false;
    *ndc_x = x1 / (-z2) / (t * aspect);
    *ndc_y = y2 / (-z2) / t;
    return true;
}
