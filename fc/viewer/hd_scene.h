// hd_scene.h: what the realistic renderer draws (piece L1): ground, buildings with windows and roofs, pillars, leafy trees, landing pads and
// the detailed drone. The physics does not change: every shape here sits exactly where World::solid says it is.
#pragma once
#include "hd_render.h"
#include "drone_draw.h"
#include "world_draw.h"
#include "scenery.h"
#include "ground.h"

namespace hd {

// the hills to draw (null = flat)
inline const Ground*& hills() { static const Ground* g = nullptr;  return g; }

inline void hill_mesh(const Ground& g) {
    const float step = 6.0f, half = 396.0f;
    auto put = [&](float x, float z) {
        const double n = -z, e = x, d = 1.0;
        const float h = (float)g.height(n, e), dn = (float)(g.height(n + d, e) - g.height(n - d, e)) / 2, de = (float)(g.height(n, e + d) - g.height(n, e - d)) / 2;
        const float len = std::sqrt(de * de + 1 + dn * dn);
        glNormal3f(-de / len, 1 / len, dn / len);  glVertex3f(x, h - 0.01f, z);
    };
    for (float z = -half; z < half; z += step) {
        glBegin(GL_QUAD_STRIP);
        for (float x = -half; x <= half; x += step) { put(x, z);  put(x, z + step); }
        glEnd();
    }
}

inline Light light_at(double hour, double fog) {
    const wd::Sun s = wd::sun_at(hour);
    Light L;  const float d = s.daylight, dusk = std::max(0.0f, 1.0f - std::fabs(s.elevation_deg) / 18.0f);
    for (int i = 0; i < 3; ++i) { L.sun_dir[i] = s.dir[i];  L.horizon[i] = s.horizon[i];  L.zenith[i] = s.zenith[i]; }
    const float sun_day[3] = {3.1f, 2.85f, 2.5f}, sun_dusk[3] = {2.6f, 1.35f, 0.55f}, sun_night[3] = {0.30f, 0.38f, 0.62f};
    const float sky_day[3] = {0.36f, 0.50f, 0.78f}, sky_night[3] = {0.055f, 0.075f, 0.14f}, gnd_day[3] = {0.19f, 0.17f, 0.12f}, gnd_night[3] = {0.028f, 0.028f, 0.034f};
    for (int i = 0; i < 3; ++i) {
        const float sun = sun_day[i] + (sun_dusk[i] - sun_day[i]) * dusk;
        L.sun_col[i] = (sun_night[i] + (sun - sun_night[i]) * d) * (1.0f - 0.7f * (float)fog);
        L.sky_col[i] = sky_night[i] + (sky_day[i] - sky_night[i]) * d;
        L.ground_col[i] = gnd_night[i] + (gnd_day[i] - gnd_night[i]) * d;
    }
    L.fog = (float)fog;  L.daylight = d;
    return L;
}

inline void box(float x0, float x1, float y0, float y1, float z0, float z1) {
    glBegin(GL_QUADS);
    glNormal3f(0, 0, -1);  glVertex3f(x0, y0, z0);  glVertex3f(x1, y0, z0);  glVertex3f(x1, y1, z0);  glVertex3f(x0, y1, z0);
    glNormal3f(0, 0, 1);   glVertex3f(x0, y0, z1);  glVertex3f(x1, y0, z1);  glVertex3f(x1, y1, z1);  glVertex3f(x0, y1, z1);
    glNormal3f(-1, 0, 0);  glVertex3f(x0, y0, z0);  glVertex3f(x0, y0, z1);  glVertex3f(x0, y1, z1);  glVertex3f(x0, y1, z0);
    glNormal3f(1, 0, 0);   glVertex3f(x1, y0, z0);  glVertex3f(x1, y0, z1);  glVertex3f(x1, y1, z1);  glVertex3f(x1, y1, z0);
    glNormal3f(0, 1, 0);   glVertex3f(x0, y1, z0);  glVertex3f(x1, y1, z0);  glVertex3f(x1, y1, z1);  glVertex3f(x0, y1, z1);
    glEnd();
}

inline void building(const Box& b, int index) {
    static const float pal[6][3] = {{0.80f, 0.76f, 0.69f}, {0.66f, 0.34f, 0.25f}, {0.86f, 0.84f, 0.80f}, {0.52f, 0.58f, 0.64f}, {0.84f, 0.66f, 0.44f}, {0.62f, 0.62f, 0.60f}};
    const float* c = pal[index % 6];
    const float x0 = (float)b.e0, x1 = (float)b.e1, z0 = (float)-b.n1, z1 = (float)-b.n0, h = (float)b.h;
    hdm::mat(c[0], c[1], c[2], 0.85f, 0.0f, hdm::FACADE);
    box(x0, x1, 0, h, z0, z1);
    hdm::mat(0.34f, 0.33f, 0.32f, 0.9f, 0.0f, hdm::ROAD);                                  // flat roof, inside the walls
    glBegin(GL_QUADS);  glNormal3f(0, 1, 0);  glVertex3f(x0, h + 0.02f, z0);  glVertex3f(x1, h + 0.02f, z0);  glVertex3f(x1, h + 0.02f, z1);  glVertex3f(x0, h + 0.02f, z1);  glEnd();
    hdm::mat(c[0] * 0.8f, c[1] * 0.8f, c[2] * 0.8f, 0.8f);                                 // a low wall round the roof
    const float t = 0.25f, p = 0.45f;
    box(x0, x1, h, h + p, z0, z0 + t);  box(x0, x1, h, h + p, z1 - t, z1);  box(x0, x0 + t, h, h + p, z0, z1);  box(x1 - t, x1, h, h + p, z0, z1);
    hdm::mat(0.70f, 0.72f, 0.74f, 0.45f, 0.6f);                                            // machines on the roof
    for (int k = 0; k < 3; ++k) {
        const float u = wd::hash01(index, k, 1), v = wd::hash01(index, k, 2);
        const float cx = x0 + 1.0f + u * std::max(0.1f, x1 - x0 - 2.0f), cz = z0 + 1.0f + v * std::max(0.1f, z1 - z0 - 2.0f);
        box(cx - 0.45f, cx + 0.45f, h, h + 0.35f + 0.4f * wd::hash01(index, k, 3), cz - 0.35f, cz + 0.35f);
    }
}

inline void blob(float cx, float cy, float cz, float r, unsigned seed) {                    // a lumpy ball of leaves
    const int na = 9, nb = 12;
    auto put = [&](int a, int b) {
        const float u = 3.14159265f * a / na - 1.5707963f, v = 6.2831853f * (b % nb) / nb;
        const float rr = r * (0.82f + 0.36f * wd::hash01(seed, (unsigned)a, (unsigned)(b % nb)));
        const float x = std::cos(u) * std::cos(v), y = std::sin(u), z = std::cos(u) * std::sin(v);
        glNormal3f(x, y, z);  glVertex3f(cx + rr * x, cy + rr * y * 0.85f, cz + rr * z);
    };
    for (int a = 0; a < na; ++a) { glBegin(GL_QUAD_STRIP);  for (int b = 0; b <= nb; ++b) { put(a, b);  put(a + 1, b); }  glEnd(); }
}

inline void cylinder_thing(const Cyl& c, int index) {
    const float cx = (float)c.e, cz = (float)-c.n, r = (float)c.r, h = (float)c.h;
    if (!c.tree) {
        hdm::mat(0.70f, 0.69f, 0.66f, 0.8f, 0.0f, hdm::ROAD);  wd::solid_cyl(cx, cz, r, 0, h, 24);
        glBegin(GL_TRIANGLE_FAN);  glNormal3f(0, 1, 0);  glVertex3f(cx, h, cz);  for (int i = 0; i <= 24; ++i) { const float a = 6.2831853f * i / 24;  glVertex3f(cx + r * std::cos(a), h, cz + r * std::sin(a)); }  glEnd();
        hdm::mat(0.95f, 0.45f, 0.05f, 0.6f);  wd::solid_cyl(cx, cz, r * 1.02f, h * 0.80f, h * 0.86f, 24);
        return;
    }
    hdm::mat(0.33f, 0.23f, 0.15f, 0.95f);  wd::solid_cyl(cx, cz, r * 0.8f, 0, 0.62f * h, 12);
    const float R = 0.20f * h + 0.35f;
    const float g = wd::hash01((unsigned)index, 5);
    hdm::mat(0.16f + 0.10f * g, 0.38f + 0.08f * g, 0.09f, 0.9f, 0.0f, hdm::LEAVES);
    blob(cx, 0.72f * h, cz, R, 40u + (unsigned)index);
    for (int k = 0; k < 4; ++k) {
        const float a = 6.2831853f * (k / 4.0f + wd::hash01((unsigned)index, (unsigned)k));
        blob(cx + 0.62f * R * std::cos(a), 0.62f * h + 0.22f * h * wd::hash01((unsigned)index, (unsigned)k, 9), cz + 0.62f * R * std::sin(a), R * 0.66f, 80u + (unsigned)(index * 7 + k));
    }
}

inline void pad(const Circle& c) {
    const float cx = (float)c.e, cz = (float)-c.n, r = (float)c.r;
    auto disc = [&](float rr, float y) {
        glBegin(GL_TRIANGLE_FAN);  glNormal3f(0, 1, 0);  glVertex3f(cx, y, cz);
        for (int i = 0; i <= 48; ++i) { const float a = 6.2831853f * i / 48;  glVertex3f(cx + rr * std::cos(a), y, cz + rr * std::sin(a)); }
        glEnd();
    };
    auto quad = [&](float x0, float x1, float z0, float z1, float y) {
        glBegin(GL_QUADS);  glNormal3f(0, 1, 0);  glVertex3f(x0, y, z0);  glVertex3f(x1, y, z0);  glVertex3f(x1, y, z1);  glVertex3f(x0, y, z1);  glEnd();
    };
    hdm::mat(0.36f, 0.37f, 0.39f, 0.9f, 0.0f, hdm::ROAD);  disc(r, 0.008f);
    hdm::mat(0.95f, 0.62f, 0.05f, 0.7f);                   disc(r * 0.82f, 0.012f);
    hdm::mat(0.20f, 0.21f, 0.23f, 0.9f, 0.0f, hdm::ROAD);  disc(r * 0.72f, 0.016f);
    hdm::mat(0.94f, 0.94f, 0.92f, 0.7f);
    quad(cx - r * 0.36f, cx - r * 0.22f, cz - r * 0.42f, cz + r * 0.42f, 0.020f);
    quad(cx + r * 0.22f, cx + r * 0.36f, cz - r * 0.42f, cz + r * 0.42f, 0.020f);
    quad(cx - r * 0.22f, cx + r * 0.22f, cz - r * 0.07f, cz + r * 0.07f, 0.020f);
}

inline void solids(const World& w, const Scenery& sc) {
    int i = 0;
    for (const Box& b : w.solid.boxes) if (!b.hidden) building(b, i++);
    i = 0;
    for (const Cyl& c : w.solid.cyls) if (!c.hidden) cylinder_thing(c, i++);
    for (const Cyl& c : sc.trees) cylinder_thing(c, i++);
    scenery_buildings(sc);
}

// the whole picture: shadows, sky, ground, world, drone. `look` is the drone look chosen in the menu.
inline void scene(const View& v, const World& w, bool town, const Scenery& sc, const dm::Rig& rig, int look, int theme, Vec3 pos, Quat q, double hour, double fog, float t) {
    Renderer& R = renderer();
    const Light L = light_at(hour, fog);
    const hdm::Frame4 f = dd::frame_of(rig);
    const bool hd_drone = look == dm::CUBE_HD;
    auto drone = [&](bool shadow) {
        if (hd_drone) {
            GLdouble M[16];  dd::model_matrix(pos, q, 1.0, hdm::leg_depth(f), M);
            glPushMatrix();  glMultMatrixd(M);  hdm::solid(f);  if (!shadow) hdm::props_blur(f);  glPopMatrix();
        } else dd::draw_any(look, theme, rig, pos, q);                    // the other looks light themselves
    };
    const GlPoint p = ned_to_gl(pos);
    auto casters = [&]() { drone(true);  if (town) solids(w, sc); };
    if (!v.reuse_shadows) {
        R.shadow_pass(0, L, p.x, p.y, p.z, std::max(2.5f, 6.0f * hdm::scale_of(f)), casters);
        R.shadow_pass(1, L, p.x, 0, p.z, 70.0f, casters);
    }
    glViewport(v.x, v.y, v.w, v.h);
    R.find_view_inverse(v);
    R.sky(v, L, t);
    R.begin(v, L, t);
    hdm::mat(0.25f, 0.35f, 0.12f, 0.95f, 0.0f, hdm::GROUND);                               // the ground, 800 m across
    if (hills()) hill_mesh(*hills());
    else { glBegin(GL_QUADS);  glNormal3f(0, 1, 0);  glVertex3f(-400, -0.01f, -400);  glVertex3f(400, -0.01f, -400);  glVertex3f(400, -0.01f, 400);  glVertex3f(-400, -0.01f, 400);  glEnd(); }
    if (town) { scenery_ground(sc);  for (const Circle& c : w.pads) pad(c);  solids(w, sc); }
    if (hd_drone) drone(false);
    R.end();
    if (!hd_drone) drone(false);
    if (town) { World marks;  marks.nofly = w.nofly;  marks.solid.zones = w.solid.zones;  wd::draw_markings(marks, false, t); }
}

}  // namespace hd
