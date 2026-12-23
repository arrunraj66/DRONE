// drone_model.h: solid, lit 3D models of the drone for the viewers (several looks), built only from OpenGL fixed-function calls.
// The motor positions and spin directions come from the SAME config the simulator uses; every model is scaled so that its motors sit
// exactly where your vehicle.cfg puts them (so a bigger vehicle.cfg gives a bigger drone). The models are only a picture: the physics never sees them.
// Authoring frame of the models: x forward, y right, z UP, in metres for a REFERENCE vehicle; the whole model is then scaled to your motor spacing.
#pragma once
#include <GLFW/glfw3.h>
#include <algorithm>
#include <array>
#include <cmath>
#include "frames.h"
#include "quadsim.h"

namespace dm {

struct Rgb { float r, g, b; };
struct Theme { const char* name; Rgb arm_front, arm_rear, body, accent, prop, prop_tip, battery; };
inline const Theme THEMES[] = {
    {"CARBON ORANGE", {1.00f, 0.50f, 0.05f}, {0.12f, 0.12f, 0.13f}, {0.10f, 0.10f, 0.11f}, {1.00f, 0.50f, 0.05f}, {0.07f, 0.07f, 0.08f}, {0.95f, 0.95f, 0.95f}, {0.15f, 0.25f, 0.70f}},
    {"WHITE AND BLUE", {0.95f, 0.95f, 0.97f}, {0.88f, 0.88f, 0.92f}, {0.93f, 0.93f, 0.96f}, {0.10f, 0.35f, 0.90f}, {0.15f, 0.15f, 0.17f}, {0.10f, 0.35f, 0.90f}, {0.10f, 0.10f, 0.12f}},
    {"STEALTH RED", {0.78f, 0.05f, 0.08f}, {0.10f, 0.10f, 0.11f}, {0.08f, 0.08f, 0.09f}, {0.85f, 0.05f, 0.10f}, {0.05f, 0.05f, 0.06f}, {0.85f, 0.05f, 0.10f}, {0.20f, 0.20f, 0.22f}},
    {"FOREST GREEN", {0.25f, 0.45f, 0.20f}, {0.20f, 0.30f, 0.18f}, {0.18f, 0.26f, 0.16f}, {0.95f, 0.80f, 0.10f}, {0.09f, 0.11f, 0.08f}, {0.95f, 0.80f, 0.10f}, {0.60f, 0.45f, 0.10f}},
};
inline constexpr int N_THEMES = 4;
enum Model { WIRE = 0, CAMERA, RACER, DUCTED, HEAVY, X500, VISION, CUBE_HD, N_MODELS };      // X500 is the real mesh look, drawn by drone_draw.h
inline const char* const MODEL_NAMES[] = {"WIREFRAME", "CAMERA DRONE", "RACER", "DUCTED WHOOP", "HEAVY LIFT", "PX4 X500 MESH", "PX4 VISION (NEON)", "CUBE QUAD (HD)"};
inline const char* const THEME_NAMES[] = {THEMES[0].name, THEMES[1].name, THEMES[2].name, THEMES[3].name};

struct Ctx {                                           // where the drone is, and how big
    Vec3 pos;  Quat q;  double sc = 1;  double lift = 0;      // lift: how far to raise the model so its feet touch the ground (GL metres)
    float alpha = 1;
    void col(Rgb c) const { glColor4f(c.r, c.g, c.b, alpha); }
    // a point/normal given in the model frame (forward, right, up)
    void v(double f, double r, double u) const {
        const Vec3 body{f * sc, r * sc, -u * sc};
        GlPoint g = ned_to_gl(rotate(q, body) + pos);
        glVertex3f(g.x, g.y + (float)lift, g.z);
    }
    void v(Vec3 a) const { v(a.x, a.y, a.z); }
    void n(Vec3 a) const { GlPoint g = ned_to_gl(rotate(q, Vec3{a.x, a.y, -a.z}));  glNormal3f(g.x, g.y, g.z); }
};
inline Vec3 vadd(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 vmul(Vec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 xprod(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double vlen(Vec3 a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }
inline Vec3 vunit(Vec3 a) { const double l = vlen(a);  return l > 0 ? vmul(a, 1 / l) : a; }

// A box with centre c, three perpendicular unit directions e1 e2 e3 and half sizes h1 h2 h3.
inline void obox(const Ctx& C, Vec3 c, Vec3 e1, Vec3 e2, Vec3 e3, double h1, double h2, double h3) {
    const Vec3 E[3] = {e1, e2, e3};  const double H[3] = {h1, h2, h3};
    glBegin(GL_QUADS);
    for (int a = 0; a < 3; ++a) for (int sgn = -1; sgn <= 1; sgn += 2) {
        const Vec3 nrm = vmul(E[a], sgn), u = E[(a + 1) % 3], w = E[(a + 2) % 3];
        const double hu = H[(a + 1) % 3], hw = H[(a + 2) % 3];
        const Vec3 base = vadd(c, vmul(nrm, H[a]));
        C.n(nrm);
        C.v(vadd(vadd(base, vmul(u, -hu)), vmul(w, -hw)));  C.v(vadd(vadd(base, vmul(u, hu)), vmul(w, -hw)));
        C.v(vadd(vadd(base, vmul(u, hu)), vmul(w, hw)));    C.v(vadd(vadd(base, vmul(u, -hu)), vmul(w, hw)));
    }
    glEnd();
}
inline void box(const Ctx& C, double f, double r, double u, double hf, double hr, double hu) { obox(C, {f, r, u}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, hf, hr, hu); }
// A flat bar from a to b (both in the horizontal plane at the same height), width w and thickness t.
inline void bar(const Ctx& C, Vec3 a, Vec3 b, double w, double t) {
    const Vec3 d = vunit({b.x - a.x, b.y - a.y, 0});
    obox(C, vmul(vadd(a, b), 0.5), d, {-d.y, d.x, 0}, {0, 0, 1}, vlen({b.x - a.x, b.y - a.y, 0}) / 2, w / 2, t / 2);
}
// A round tube from a to b with radius r; caps = close the ends.
inline void tube(const Ctx& C, Vec3 a, Vec3 b, double r, bool caps = true, int seg = 14) {
    const Vec3 d = vunit({b.x - a.x, b.y - a.y, b.z - a.z});
    const Vec3 helper = std::fabs(d.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
    const Vec3 p1 = vunit(xprod(d, helper)), p2 = xprod(d, p1);
    glBegin(GL_QUADS);
    for (int i = 0; i < seg; ++i) {
        const double t0 = 2 * 3.14159265358979 * i / seg, t1 = 2 * 3.14159265358979 * (i + 1) / seg;
        const Vec3 n0 = vadd(vmul(p1, std::cos(t0)), vmul(p2, std::sin(t0))), n1 = vadd(vmul(p1, std::cos(t1)), vmul(p2, std::sin(t1)));
        C.n(n0);  C.v(vadd(a, vmul(n0, r)));  C.v(vadd(b, vmul(n0, r)));
        C.n(n1);  C.v(vadd(b, vmul(n1, r)));  C.v(vadd(a, vmul(n1, r)));
    }
    glEnd();
    if (caps) for (int e = 0; e < 2; ++e) {
        const Vec3 c = e ? b : a, nrm = e ? d : vmul(d, -1);
        glBegin(GL_TRIANGLE_FAN);  C.n(nrm);  C.v(c);
        for (int i = 0; i <= seg; ++i) { const double t = 2 * 3.14159265358979 * i / seg;  C.v(vadd(c, vmul(vadd(vmul(p1, std::cos(t)), vmul(p2, std::sin(t))), r))); }
        glEnd();
    }
}
inline void cyl(const Ctx& C, double f, double r_, double u0, double u1, double rad) { tube(C, {f, r_, u0}, {f, r_, u1}, rad); }     // an upright cylinder
inline void sphere(const Ctx& C, Vec3 c, double r, int st = 8, int sl = 14) {
    const double PI = 3.14159265358979;
    for (int i = 0; i < st; ++i) {
        const double a0 = PI * i / st - PI / 2, a1 = PI * (i + 1) / st - PI / 2;
        glBegin(GL_QUAD_STRIP);
        for (int j = 0; j <= sl; ++j) {
            const double t = 2 * PI * j / sl;
            const Vec3 n0{std::cos(a0) * std::cos(t), std::cos(a0) * std::sin(t), std::sin(a0)}, n1{std::cos(a1) * std::cos(t), std::cos(a1) * std::sin(t), std::sin(a1)};
            C.n(n1);  C.v(vadd(c, vmul(n1, r)));  C.n(n0);  C.v(vadd(c, vmul(n0, r)));
        }
        glEnd();
    }
}
// An upright open wall (a duct): between heights u0 and u1, radius rad; both sides lit. Plus rim rings at the top and bottom.
inline void duct(const Ctx& C, double f, double r_, double u0, double u1, double rin, double rout, Rgb c1, Rgb c2) {
    const double PI = 3.14159265358979;  const int seg = 28;
    for (int side = 0; side < 2; ++side) {
        const double rad = side ? rin : rout, s = side ? -1 : 1;
        C.col(side ? c2 : c1);  glBegin(GL_QUADS);
        for (int i = 0; i < seg; ++i) {
            const double t0 = 2 * PI * i / seg, t1 = 2 * PI * (i + 1) / seg;
            C.n({s * std::cos(t0), s * std::sin(t0), 0});  C.v(f + rad * std::cos(t0), r_ + rad * std::sin(t0), u0);  C.v(f + rad * std::cos(t0), r_ + rad * std::sin(t0), u1);
            C.n({s * std::cos(t1), s * std::sin(t1), 0});  C.v(f + rad * std::cos(t1), r_ + rad * std::sin(t1), u1);  C.v(f + rad * std::cos(t1), r_ + rad * std::sin(t1), u0);
        }
        glEnd();
    }
    C.col(c1);  glBegin(GL_QUADS);
    for (int e = 0; e < 2; ++e) for (int i = 0; i < seg; ++i) {
        const double t0 = 2 * PI * i / seg, t1 = 2 * PI * (i + 1) / seg, u = e ? u1 : u0;
        C.n({0, 0, e ? 1.0 : -1.0});
        C.v(f + rin * std::cos(t0), r_ + rin * std::sin(t0), u);  C.v(f + rout * std::cos(t0), r_ + rout * std::sin(t0), u);
        C.v(f + rout * std::cos(t1), r_ + rout * std::sin(t1), u);  C.v(f + rin * std::cos(t1), r_ + rin * std::sin(t1), u);
    }
    glEnd();
}
// One propeller: nb blades, radius R, hub at (f, r_, u), turned by angle a (radians, seen from above, clockwise positive).
inline void propeller(const Ctx& C, double f, double r_, double u, double R, int nb, double a, Rgb blade, Rgb tip) {
    const double PI = 3.14159265358979;
    for (int k = 0; k < nb; ++k) {
        const double ang = a + 2 * PI * k / nb, c = std::cos(ang), s = std::sin(ang);
        const double rad[5] = {0.10, 0.35, 0.62, 0.86, 1.0}, wid[5] = {0.05, 0.11, 0.12, 0.09, 0.04};     // half width along the blade
        for (int i = 0; i < 4; ++i) {
            const bool is_tip = i == 3;
            C.col(is_tip ? tip : blade);
            glBegin(GL_QUADS);  C.n({0, 0, 1});
            for (int p = 0; p < 4; ++p) {
                const int j = (p < 2) ? i : i + 1;  const double side = (p == 0 || p == 3) ? -1 : 1;
                const double rr = rad[j] * R, w = wid[j] * R * side;
                C.v(f + rr * c - w * s, r_ + rr * s + w * c, u + 0.003 * R * (rad[j] - 0.5));
            }
            glEnd();
        }
    }
}
// A see-through disc where the propeller turns (the blur of a fast propeller).
inline void blur_disc(Ctx C, double f, double r_, double u, double R, Rgb colour, float alpha) {
    C.alpha = alpha;  C.col(colour);
    glBegin(GL_TRIANGLE_FAN);  C.n({0, 0, 1});  C.v(f, r_, u);
    for (int i = 0; i <= 28; ++i) { const double t = 2 * 3.14159265358979 * i / 28;  C.v(f + R * std::cos(t), r_ + R * std::sin(t), u); }
    glEnd();
}

struct Look { int model = CAMERA, theme = 0; };
struct Rig {                                            // everything a model needs besides the pose
    std::array<double, 4> mx, my, spin, w;              // motor positions (FRD metres), spin signs, real motor speeds (rad/s)
    std::array<double, 4> angle;                        // how far each propeller picture has turned (radians)
};

inline double nearest_spacing(const Rig& R) {
    double best = 1e9;
    for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) best = std::min(best, std::hypot(R.mx[i] - R.mx[j], R.my[i] - R.my[j]));
    return best;
}

// The solid parts. Returns the blur discs to draw afterwards (propeller f, r, u, radius).
struct Blur { double f, r, u, R; };
inline int draw_solid(const Ctx& C, int model, const Theme& T, const Rig& G, Blur out[4], double lift_ref) {
    const Rgb carbon{0.09f, 0.09f, 0.10f}, steel{0.55f, 0.56f, 0.60f}, black{0.04f, 0.04f, 0.045f}, pcb{0.05f, 0.30f, 0.18f}, lens{0.10f, 0.25f, 0.50f}, white{0.92f, 0.92f, 0.94f};
    double R_prop = 0.15, mh = 0.03;                       // propeller radius, height of the motor tops (reference metres)
    int nb = 2;
    Vec3 mp[4];
    for (int i = 0; i < 4; ++i) mp[i] = {G.mx[i] / C.sc, G.my[i] / C.sc, 0};

    if (model == CAMERA) {
        R_prop = 0.152;  mh = 0.035;  nb = 2;
        C.col(carbon);  box(C, 0, 0, 0.0, 0.095, 0.060, 0.012);  box(C, -0.005, 0, 0.034, 0.085, 0.052, 0.006);
        for (int k = 0; k < 4; ++k) tube(C, {k < 2 ? 0.07 : -0.07, k % 2 ? 0.045 : -0.045, 0.0}, {k < 2 ? 0.07 : -0.07, k % 2 ? 0.045 : -0.045, 0.034}, 0.004);
        C.col(T.battery);  box(C, 0, 0, -0.046, 0.085, 0.034, 0.022);   C.col(black);  box(C, 0, 0, -0.046, 0.012, 0.036, 0.024);
        C.col(T.accent);  box(C, 0.095, 0, 0.0, 0.004, 0.040, 0.010);                                     // front stripe
        C.col(steel);  tube(C, {-0.07, 0, 0.040}, {-0.07, 0, 0.115}, 0.004);                              // GPS mast
        C.col(white);  tube(C, {-0.07, 0, 0.115}, {-0.07, 0, 0.127}, 0.032);                              // GPS puck
        C.col(T.accent);  tube(C, {-0.07, 0, 0.127}, {-0.07, 0, 0.129}, 0.022);
        for (int i = 0; i < 4; ++i) {                                                                        // arms and legs
            C.col(mp[i].x > 0 ? T.arm_front : T.arm_rear);  tube(C, {0, 0, 0}, {mp[i].x, mp[i].y, 0}, 0.0095);
            C.col(carbon);  tube(C, {mp[i].x * 0.62, mp[i].y * 0.62, 0}, {mp[i].x * 0.62, mp[i].y * 0.80, -lift_ref + 0.004}, 0.004);
        }
        C.col(carbon);
        for (int s = -1; s <= 1; s += 2) tube(C, {0.14, s * 0.140, -lift_ref + 0.004}, {-0.14, s * 0.140, -lift_ref + 0.004}, 0.0055);   // skids
    } else if (model == RACER) {
        R_prop = 0.062;  mh = 0.020;  nb = 3;
        C.col(carbon);  box(C, 0, 0, -0.004, 0.050, 0.032, 0.0022);  box(C, 0, 0, 0.040, 0.050, 0.032, 0.0022);
        C.col(pcb);  box(C, 0, 0, 0.012, 0.034, 0.034, 0.0025);  box(C, 0, 0, 0.022, 0.034, 0.034, 0.0025);
        for (int k = 0; k < 4; ++k) { C.col(steel); tube(C, {k < 2 ? 0.026 : -0.026, k % 2 ? 0.026 : -0.026, -0.004}, {k < 2 ? 0.026 : -0.026, k % 2 ? 0.026 : -0.026, 0.040}, 0.0025); }
        C.col(T.battery);  box(C, -0.004, 0, 0.060, 0.048, 0.018, 0.016);  C.col(T.accent);  box(C, -0.004, 0, 0.060, 0.008, 0.020, 0.018);
        C.col(black);  box(C, 0.062, 0, 0.026, 0.014, 0.019, 0.019);  // camera box
        C.col(lens);  tube(C, {0.077, 0, 0.026}, {0.082, 0, 0.026}, 0.010);
        C.col(black);  tube(C, {-0.05, 0.0, 0.050}, {-0.095, 0.0, 0.085}, 0.0018);                          // antenna
        for (int i = 0; i < 4; ++i) {
            C.col(mp[i].x > 0 ? T.arm_front : T.arm_rear);  bar(C, {0, 0, 0.0}, mp[i], 0.026, 0.0045);
            C.col(carbon);  bar(C, {0, 0, 0.0}, {mp[i].x * 0.55, mp[i].y * 0.55, 0}, 0.030, 0.0045);
        }
    } else if (model == DUCTED) {
        R_prop = 0.036;  mh = 0.022;  nb = 3;
        C.col(T.body);  box(C, 0, 0, 0.0, 0.042, 0.032, 0.016);  C.col(T.accent);  box(C, 0, 0, 0.018, 0.040, 0.030, 0.002);
        C.col(T.battery);  box(C, -0.004, 0, 0.034, 0.032, 0.020, 0.014);
        C.col(black);  box(C, 0.044, 0, 0.004, 0.010, 0.018, 0.014);  C.col(lens);  tube(C, {0.054, 0, 0.004}, {0.058, 0, 0.004}, 0.008);
        for (int i = 0; i < 4; ++i) {
            C.col(T.body);  bar(C, {0, 0, 0.0}, mp[i], 0.016, 0.008);
            duct(C, mp[i].x, mp[i].y, -0.020, 0.030, 0.041, 0.047, mp[i].x > 0 ? T.arm_front : T.arm_rear, T.body);
        }
    } else {                                              // HEAVY
        R_prop = 0.26;  mh = 0.06;  nb = 2;
        C.col(T.body);  box(C, 0, 0, 0.0, 0.14, 0.10, 0.045);  C.col(T.accent);  box(C, 0, 0, 0.046, 0.12, 0.085, 0.003);
        C.col(carbon);  box(C, 0, 0, -0.070, 0.12, 0.060, 0.025);  C.col(T.battery);  box(C, 0, 0.115, 0.0, 0.10, 0.028, 0.035);  box(C, 0, -0.115, 0.0, 0.10, 0.028, 0.035);
        C.col(steel);  tube(C, {-0.10, 0, 0.046}, {-0.10, 0, 0.140}, 0.006);  C.col(white);  tube(C, {-0.10, 0, 0.140}, {-0.10, 0, 0.155}, 0.040);
        C.col(black);  sphere(C, {0.15, 0, -0.095}, 0.038);  box(C, 0.185, 0, -0.095, 0.022, 0.026, 0.026);  C.col(lens);  tube(C, {0.207, 0, -0.095}, {0.213, 0, -0.095}, 0.016);
        for (int i = 0; i < 4; ++i) {
            C.col(mp[i].x > 0 ? T.arm_front : T.arm_rear);  tube(C, {0, 0, 0.0}, {mp[i].x, mp[i].y, 0}, 0.016);
            C.col(steel);  box(C, mp[i].x * 0.30, mp[i].y * 0.30, 0.0, 0.022, 0.022, 0.026);                  // the folding joint
            C.col(carbon);  tube(C, {mp[i].x * 0.55, mp[i].y * 0.55, 0}, {mp[i].x * 0.55, mp[i].y * 0.78, -lift_ref + 0.006}, 0.0065);
        }
        C.col(carbon);
        for (int s = -1; s <= 1; s += 2) tube(C, {0.24, s * 0.250, -lift_ref + 0.006}, {-0.24, s * 0.250, -lift_ref + 0.006}, 0.009);
    }
    // motors and propellers (the same for every model, but sized per model)
    int nblur = 0;
    for (int i = 0; i < 4; ++i) {
        const double f = mp[i].x, r_ = mp[i].y, rm = R_prop * 0.15 + 0.004;
        C.col(model == RACER ? T.accent : Rgb{0.18f, 0.18f, 0.20f});  cyl(C, f, r_, 0.0, mh, rm);
        C.col(G.spin[i] > 0 ? Rgb{0.15f, 0.75f, 0.25f} : Rgb{0.65f, 0.25f, 0.80f});  cyl(C, f, r_, mh, mh + R_prop * 0.06, rm * 0.55);   // green = counter-clockwise, purple = clockwise
        propeller(C, f, r_, mh + R_prop * 0.04, R_prop, nb, G.angle[i], T.prop, T.prop_tip);
        out[nblur++] = {f, r_, mh + R_prop * 0.04, R_prop};
    }
    return nblur;
}

// Draw the whole drone: a soft shadow, the solid model with light, then the see-through propeller blur.
inline void draw_model(int model, int theme, const Rig& G, Vec3 pos_ned, Quat q) {
    const Theme& T = THEMES[theme % N_THEMES];
    Ctx C;  C.pos = pos_ned;  C.q = q;
    const double ref = model == CAMERA ? 0.346 : model == RACER ? 0.150 : model == DUCTED ? 0.130 : 0.600;
    C.sc = nearest_spacing(G) / ref;
    // the shadow: a dark disc on the ground straight below
    const GlPoint g = ned_to_gl(pos_ned);
    const float height = std::max(0.0f, g.y), rad = (float)(0.55 * C.sc * ref) * (1.0f + 0.25f * height), al = 0.30f / (1.0f + 0.5f * height);
    glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);  glDepthMask(GL_FALSE);
    glColor4f(0, 0, 0, al);  glBegin(GL_TRIANGLE_FAN);  glVertex3f(g.x, 0.004f, g.z);
    for (int i = 0; i <= 32; ++i) { const float t = 6.2831853f * i / 32;  glVertex3f(g.x + rad * std::cos(t), 0.004f, g.z + rad * std::sin(t)); }
    glEnd();
    glDepthMask(GL_TRUE);  glDisable(GL_BLEND);

    glEnable(GL_LIGHTING);  glEnable(GL_LIGHT0);  glEnable(GL_COLOR_MATERIAL);  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glEnable(GL_NORMALIZE);
    const float pos_l[4] = {0.45f, 1.0f, 0.55f, 0.0f}, amb[4] = {0.38f, 0.38f, 0.42f, 1}, dif[4] = {0.85f, 0.83f, 0.78f, 1}, spc[4] = {0.35f, 0.35f, 0.35f, 1};
    glLightfv(GL_LIGHT0, GL_POSITION, pos_l);  glLightfv(GL_LIGHT0, GL_AMBIENT, amb);  glLightfv(GL_LIGHT0, GL_DIFFUSE, dif);  glLightfv(GL_LIGHT0, GL_SPECULAR, spc);
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, spc);  glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, 24);
    Blur blur[4];
    // how tall the legs are (reference metres): the whole model is raised by this much so the feet touch the ground
    const double lift_ref = model == CAMERA ? 0.115 : model == RACER ? 0.030 : model == DUCTED ? 0.040 : 0.18;
    C.lift = lift_ref * C.sc;
    const int nb = draw_solid(C, model, T, G, blur, lift_ref);
    glDisable(GL_LIGHTING);  glDisable(GL_COLOR_MATERIAL);

    glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);  glDepthMask(GL_FALSE);
    for (int i = 0; i < nb; ++i) {
        const float a = (float)std::min(0.30, 0.30 * G.w[i] / 200.0);          // a faster propeller blurs more
        if (a > 0.02f) blur_disc(C, blur[i].f, blur[i].r, blur[i].u, blur[i].R, T.prop_tip, a);
    }
    glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
}

// The ground: a big filled square under the grid lines, so the drone and its shadow are seen against something solid.
inline void draw_ground() {
    glDisable(GL_LIGHTING);
    glColor3f(0.40f, 0.50f, 0.36f);  glBegin(GL_QUADS);
    glVertex3f(-60, -0.01f, -60);  glVertex3f(60, -0.01f, -60);  glVertex3f(60, -0.01f, 60);  glVertex3f(-60, -0.01f, 60);
    glEnd();
}

}  // namespace dm
