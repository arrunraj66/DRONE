// world_draw.h: draws the world of world.h (piece 48) in two styles: NEON (glowing wire and glass, matches the new cockpit look) and DAYLIGHT
// (solid lit blocks, trees, a sun that moves with the hour, haze). Also the flying arena (geofence, home, mission path) and rain.
// All of it is only a picture: the simulator gets the solid things from World::solid, never from here.
// Viewer axes: x east, y up, z = -north (see frames.h).
#pragma once
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <vector>
#include "world.h"

namespace wd {

constexpr float PI_F = 3.14159265f;
inline float hash01(unsigned a, unsigned b = 0, unsigned c = 0) {                   // a repeatable "random" number between 0 and 1
    unsigned h = a * 374761393u + b * 668265263u + c * 2147483647u + 1013904223u;
    h = (h ^ (h >> 13)) * 1274126177u;  h ^= h >> 16;
    return (h & 0xffffff) / 16777216.0f;
}
inline float mixf(float a, float b, float t) { return a + (b - a) * t; }

// The sun: elevation (degrees, negative = night) and the direction to it in viewer axes. 6 h = sunrise in the east, 12 h = highest in the south, 18 h = sunset in the west.
struct Sun { float elevation_deg, daylight; float dir[3]; float horizon[3], zenith[3]; };
inline Sun sun_at(double hour) {
    Sun s;
    const float el = 70.0f * std::sin(PI_F * ((float)hour - 6.0f) / 12.0f);
    s.elevation_deg = el;
    s.daylight = std::min(1.0f, std::max(0.0f, (std::sin(el * PI_F / 180.0f) + 0.12f) / 0.5f));
    const float az = (90.0f + ((float)hour - 6.0f) * 15.0f) * PI_F / 180.0f, e = std::max(el, 8.0f) * PI_F / 180.0f;     // at night the light comes from a low "moon" in the same place
    s.dir[0] = std::cos(e) * std::sin(az);  s.dir[1] = std::sin(e);  s.dir[2] = -std::cos(e) * std::cos(az);
    const float f = s.daylight;
    const float dusk = std::max(0.0f, 1.0f - std::fabs(el) / 14.0f);                // orange glow near sunrise and sunset
    const float top_day[3] = {0.16f, 0.38f, 0.78f}, top_night[3] = {0.008f, 0.014f, 0.045f};
    const float hor_day[3] = {0.78f, 0.88f, 0.96f}, hor_night[3] = {0.020f, 0.040f, 0.090f}, hor_dusk[3] = {0.95f, 0.52f, 0.28f};
    for (int i = 0; i < 3; ++i) {
        s.zenith[i] = mixf(top_night[i], top_day[i], f);
        s.horizon[i] = mixf(mixf(hor_night[i], hor_day[i], f), hor_dusk[i], dusk * 0.6f);
    }
    return s;
}

// ---- sky, ground, haze (daylight style) ----
inline void day_sky(const World& w) {
    const Sun s = sun_at(w.time_h);
    glDisable(GL_DEPTH_TEST);  glDisable(GL_LIGHTING);  glDisable(GL_FOG);
    glMatrixMode(GL_PROJECTION);  glPushMatrix();  glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);   glPushMatrix();  glLoadIdentity();
    glBegin(GL_QUADS);
    glColor3fv(s.zenith);   glVertex2f(-1, 1);   glVertex2f(1, 1);
    glColor3fv(s.horizon);  glVertex2f(1, -0.2f); glVertex2f(-1, -0.2f);
    glEnd();
    glPopMatrix();  glMatrixMode(GL_PROJECTION);  glPopMatrix();  glMatrixMode(GL_MODELVIEW);
    glEnable(GL_DEPTH_TEST);
}
inline void day_ground(const World& w) {
    const Sun s = sun_at(w.time_h);
    const float k = 0.12f + 0.88f * s.daylight;
    glDisable(GL_LIGHTING);
    glBegin(GL_TRIANGLE_FAN);
    glColor3f(0.30f * k, 0.44f * k, 0.26f * k);  glVertex3f(0, -0.01f, 0);
    glColor3fv(s.horizon);
    for (int i = 0; i <= 48; ++i) { const float t = 2 * PI_F * i / 48;  glVertex3f(160 * std::cos(t), -0.01f, 160 * std::sin(t)); }
    glEnd();
}
inline void fog_on(const World& w) {              // haze that thickens with distance; the colour is the horizon's, so far things melt into the sky
    if (w.fog <= 0.001) return;
    const Sun s = sun_at(w.time_h);
    const float col[4] = {s.horizon[0], s.horizon[1], s.horizon[2], 1};
    glEnable(GL_FOG);  glFogi(GL_FOG_MODE, GL_EXP2);  glFogf(GL_FOG_DENSITY, (float)w.fog * 0.045f);  glFogfv(GL_FOG_COLOR, col);
}
inline void fog_off() { glDisable(GL_FOG); }

// ---- little shapes ----
inline void ring(float cx, float y, float cz, float r, int n = 40) {
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < n; ++i) { const float t = 2 * PI_F * i / n;  glVertex3f(cx + r * std::cos(t), y, cz + r * std::sin(t)); }
    glEnd();
}
inline void glyph_h(float cx, float y, float cz, float s) {                          // an "H" lying on the ground
    glBegin(GL_LINES);
    glVertex3f(cx - s, y, cz - s);  glVertex3f(cx - s, y, cz + s);
    glVertex3f(cx + s, y, cz - s);  glVertex3f(cx + s, y, cz + s);
    glVertex3f(cx - s, y, cz);      glVertex3f(cx + s, y, cz);
    glEnd();
}
inline void solid_cyl(float cx, float cz, float r, float y0, float y1, int n = 14) {      // lit upright cylinder (normals point outwards)
    glBegin(GL_QUAD_STRIP);
    for (int i = 0; i <= n; ++i) {
        const float t = 2 * PI_F * i / n, c = std::cos(t), s = std::sin(t);
        glNormal3f(c, 0, s);  glVertex3f(cx + r * c, y0, cz + r * s);  glVertex3f(cx + r * c, y1, cz + r * s);
    }
    glEnd();
}
inline void solid_cone(float cx, float cz, float r, float y0, float y1, int n = 14) {
    const float h = y1 - y0, l = std::sqrt(h * h + r * r);
    glBegin(GL_TRIANGLE_FAN);
    glNormal3f(0, 1, 0);  glVertex3f(cx, y1, cz);
    for (int i = 0; i <= n; ++i) {
        const float t = 2 * PI_F * i / n, c = std::cos(t), s = std::sin(t);
        glNormal3f(c * h / l, r / l, s * h / l);  glVertex3f(cx + r * c, y0, cz + r * s);
    }
    glEnd();
}

// ---- a building ----
// The wall from (ax, az) to (bx, bz) (horizontal, viewer axes) with outward normal (nx, nz): a grid of windows, one per 3 m across and per 3 m up.
template <class F> inline void windows(float ax, float az, float bx, float bz, float nx, float nz, float h, unsigned seed, F colour_of) {
    const float L = std::hypot(bx - ax, bz - az), ux = (bx - ax) / L, uz = (bz - az) / L;
    const int cols = std::max(1, (int)(L / 3.0f)), floors = std::max(1, (int)((h - 1.0f) / 3.0f));
    const float pitch = L / cols;
    glBegin(GL_QUADS);
    for (int f = 0; f < floors; ++f) for (int c = 0; c < cols; ++c) {
        float rgba[4];
        if (!colour_of(hash01(seed, f, c), rgba)) continue;
        glColor4fv(rgba);
        const float u0 = (c + 0.5f) * pitch - 0.6f, u1 = u0 + 1.2f, y0 = f * 3.0f + 1.0f, y1 = y0 + 1.4f, o = 0.03f;
        glVertex3f(ax + ux * u0 + nx * o, y0, az + uz * u0 + nz * o);  glVertex3f(ax + ux * u1 + nx * o, y0, az + uz * u1 + nz * o);
        glVertex3f(ax + ux * u1 + nx * o, y1, az + uz * u1 + nz * o);  glVertex3f(ax + ux * u0 + nx * o, y1, az + uz * u0 + nz * o);
    }
    glEnd();
}

inline void draw_buildings(const World& w, bool neon, double t) {
    const Sun sun = sun_at(w.time_h);
    int index = 0;
    for (const Box& b : w.solid.boxes) {
        const unsigned seed = 100 + index++;
        const float x0 = (float)b.e0, x1 = (float)b.e1, z0 = (float)-b.n1, z1 = (float)-b.n0, h = (float)b.h;
        // the four walls as (a, b, outward normal): north, east, south, west
        struct Wall { float ax, az, bx, bz, nx, nz; };
        const Wall walls[4] = {{x1, z0, x0, z0, 0, -1}, {x1, z1, x1, z0, 1, 0}, {x0, z1, x1, z1, 0, 1}, {x0, z0, x0, z1, -1, 0}};
        if (neon) {
            glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE);  glDepthMask(GL_FALSE);
            glColor4f(0.02f, 0.16f, 0.21f, 0.55f);                                           // glass: dark teal, you can see the grid through it
            glBegin(GL_QUADS);
            for (const Wall& k : walls) { glVertex3f(k.ax, 0, k.az);  glVertex3f(k.bx, 0, k.bz);  glVertex3f(k.bx, h, k.bz);  glVertex3f(k.ax, h, k.az); }
            glColor4f(0.03f, 0.22f, 0.28f, 0.7f);
            glVertex3f(x0, h, z0);  glVertex3f(x1, h, z0);  glVertex3f(x1, h, z1);  glVertex3f(x0, h, z1);
            glEnd();
            for (const Wall& k : walls) windows(k.ax, k.az, k.bx, k.bz, k.nx, k.nz, h, seed + (unsigned)(k.nx * 3 + k.nz * 7 + 20),
                                                [&](float r, float* c) { if (r > 0.3f) return false;  c[0] = 0.2f; c[1] = 0.85f; c[2] = 1.0f; c[3] = 0.22f + 0.1f * std::sin((float)t * 2.0f + r * 40.0f);  return true; });
            glLineWidth(1.5f);  glEnable(GL_LINE_SMOOTH);
            glColor4f(0.25f, 0.95f, 1.0f, 0.95f);                                            // the edges
            glBegin(GL_LINES);
            const float xs[2] = {x0, x1}, zs[2] = {z0, z1};
            for (int i = 0; i < 2; ++i) for (int j = 0; j < 2; ++j) { glVertex3f(xs[i], 0, zs[j]);  glVertex3f(xs[i], h, zs[j]); }
            for (int i = 0; i < 2; ++i) {
                glVertex3f(xs[0], h * i, zs[0]);  glVertex3f(xs[1], h * i, zs[0]);  glVertex3f(xs[0], h * i, zs[1]);  glVertex3f(xs[1], h * i, zs[1]);
                glVertex3f(xs[0], h * i, zs[0]);  glVertex3f(xs[0], h * i, zs[1]);  glVertex3f(xs[1], h * i, zs[0]);  glVertex3f(xs[1], h * i, zs[1]);
            }
            glColor4f(0.25f, 0.95f, 1.0f, 0.16f);                                            // a faint line at every floor
            for (float y = 3; y < h; y += 3) {
                glVertex3f(x0, y, z0);  glVertex3f(x1, y, z0);  glVertex3f(x1, y, z0);  glVertex3f(x1, y, z1);
                glVertex3f(x1, y, z1);  glVertex3f(x0, y, z1);  glVertex3f(x0, y, z1);  glVertex3f(x0, y, z0);
            }
            glEnd();
            glLineWidth(1);  glDisable(GL_LINE_SMOOTH);
            glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
        } else {
            static const float pal[4][3] = {{0.74f, 0.72f, 0.68f}, {0.62f, 0.64f, 0.68f}, {0.78f, 0.70f, 0.62f}, {0.56f, 0.58f, 0.60f}};
            const float* pc = pal[(index - 1) % 4];
            const float light_dir[4] = {sun.dir[0], sun.dir[1], sun.dir[2], 0};
            const float day = sun.daylight, amb = 0.22f + 0.30f * day, dif = 0.10f + 0.80f * day;
            const float la[4] = {amb, amb, amb * 1.1f, 1}, ld[4] = {dif, dif * 0.97f, dif * 0.9f, 1};
            glEnable(GL_LIGHTING);  glEnable(GL_LIGHT0);  glEnable(GL_COLOR_MATERIAL);  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);  glEnable(GL_NORMALIZE);
            glLightfv(GL_LIGHT0, GL_POSITION, light_dir);  glLightfv(GL_LIGHT0, GL_AMBIENT, la);  glLightfv(GL_LIGHT0, GL_DIFFUSE, ld);
            glColor3fv(pc);
            glBegin(GL_QUADS);
            for (const Wall& k : walls) { glNormal3f(k.nx, 0, k.nz);  glVertex3f(k.ax, 0, k.az);  glVertex3f(k.bx, 0, k.bz);  glVertex3f(k.bx, h, k.bz);  glVertex3f(k.ax, h, k.az); }
            glColor3f(pc[0] * 0.7f, pc[1] * 0.7f, pc[2] * 0.7f);
            glNormal3f(0, 1, 0);  glVertex3f(x0, h, z0);  glVertex3f(x1, h, z0);  glVertex3f(x1, h, z1);  glVertex3f(x0, h, z1);
            glEnd();
            glDisable(GL_LIGHTING);  glDisable(GL_COLOR_MATERIAL);
            const bool night = day < 0.35f;
            for (const Wall& k : walls) windows(k.ax, k.az, k.bx, k.bz, k.nx, k.nz, h, seed + (unsigned)(k.nx * 3 + k.nz * 7 + 20),
                [&](float r, float* c) {
                    if (night && r < 0.45f) { c[0] = 1.0f; c[1] = 0.84f; c[2] = 0.45f; c[3] = 1; return true; }     // a lit window
                    const float g = 0.35f + 0.65f * day;  c[0] = 0.16f * g; c[1] = 0.24f * g; c[2] = 0.32f * g; c[3] = 1;  return true;
                });
        }
    }
}

// ---- trees, pillars ----
inline void draw_cylinders(const World& w, bool neon) {
    const Sun sun = sun_at(w.time_h);
    const float day = sun.daylight;
    for (const Cyl& c : w.solid.cyls) {
        const float cx = (float)c.e, cz = (float)-c.n, r = (float)c.r, h = (float)c.h;
        if (neon) {
            glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE);  glDepthMask(GL_FALSE);  glEnable(GL_LINE_SMOOTH);
            const float tr = c.tree ? 0.55f * h : h;
            glColor4f(0.25f, 0.95f, 1.0f, 0.9f);
            for (float y = 0; y <= tr + 0.001f; y += std::max(0.5f, tr / 6)) ring(cx, y, cz, r, 14);
            glBegin(GL_LINES);
            for (int i = 0; i < 6; ++i) { const float a = 2 * PI_F * i / 6;  glVertex3f(cx + r * std::cos(a), 0, cz + r * std::sin(a));  glVertex3f(cx + r * std::cos(a), tr, cz + r * std::sin(a)); }
            glEnd();
            if (c.tree) {
                const float R = 0.26f * h + 0.5f;
                glColor4f(0.30f, 1.0f, 0.60f, 0.85f);
                for (int k = 0; k < 3; ++k) { const float y0 = 0.35f * h + k * 0.2f * h, rr = R * (1.0f - 0.25f * k);  ring(cx, y0, cz, rr, 18);
                    glBegin(GL_LINES);  for (int i = 0; i < 6; ++i) { const float a = 2 * PI_F * i / 6;  glVertex3f(cx + rr * std::cos(a), y0, cz + rr * std::sin(a));  glVertex3f(cx, y0 + 0.28f * h, cz); }  glEnd(); }
            }
            glDepthMask(GL_TRUE);  glDisable(GL_BLEND);  glDisable(GL_LINE_SMOOTH);
        } else {
            const float amb = 0.22f + 0.30f * day, dif = 0.10f + 0.80f * day;
            const float light_dir[4] = {sun.dir[0], sun.dir[1], sun.dir[2], 0}, la[4] = {amb, amb, amb, 1}, ld[4] = {dif, dif, dif * 0.95f, 1};
            glEnable(GL_LIGHTING);  glEnable(GL_LIGHT0);  glEnable(GL_COLOR_MATERIAL);  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);  glEnable(GL_NORMALIZE);
            glLightfv(GL_LIGHT0, GL_POSITION, light_dir);  glLightfv(GL_LIGHT0, GL_AMBIENT, la);  glLightfv(GL_LIGHT0, GL_DIFFUSE, ld);
            if (!c.tree) { glColor3f(0.62f, 0.62f, 0.60f);  solid_cyl(cx, cz, r, 0, h);  glNormal3f(0, 1, 0);
                           glBegin(GL_TRIANGLE_FAN);  glVertex3f(cx, h, cz);  for (int i = 0; i <= 14; ++i) { const float a = 2 * PI_F * i / 14;  glVertex3f(cx + r * std::cos(a), h, cz + r * std::sin(a)); }  glEnd(); }
            else {
                glColor3f(0.36f, 0.24f, 0.14f);  solid_cyl(cx, cz, r, 0, 0.6f * h);
                const float R = 0.26f * h + 0.5f, g = 0.8f + 0.2f * hash01((unsigned)(c.n * 7), (unsigned)(c.e * 13));
                for (int k = 0; k < 3; ++k) { glColor3f(0.12f * g, 0.40f * g, 0.14f * g);  solid_cone(cx, cz, R * (1.0f - 0.25f * k), 0.3f * h + k * 0.2f * h, 0.3f * h + k * 0.2f * h + 0.38f * h); }
            }
            glDisable(GL_LIGHTING);  glDisable(GL_COLOR_MATERIAL);
        }
    }
}

// ---- pads, no-fly circles, wind columns ----
inline void draw_markings(const World& w, bool neon, double t) {
    glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, neon ? GL_ONE : GL_ONE_MINUS_SRC_ALPHA);  glDepthMask(GL_FALSE);  glEnable(GL_LINE_SMOOTH);
    for (const Circle& c : w.pads) {                                                          // landing pads
        const float cx = (float)c.e, cz = (float)-c.n, r = (float)c.r;
        if (!neon) {
            glColor4f(0.35f, 0.36f, 0.38f, 1);  glBegin(GL_TRIANGLE_FAN);  glVertex3f(cx, 0.015f, cz);
            for (int i = 0; i <= 40; ++i) { const float a = 2 * PI_F * i / 40;  glVertex3f(cx + r * std::cos(a), 0.015f, cz + r * std::sin(a)); }  glEnd();
            glColor4f(0.95f, 0.95f, 0.95f, 1);
        } else glColor4f(0.25f, 0.95f, 1.0f, 0.9f);
        glLineWidth(2.5f);  ring(cx, 0.03f, cz, r * 0.92f, 48);  ring(cx, 0.03f, cz, r * 0.7f, 48);  glyph_h(cx, 0.03f, cz, r * 0.3f);
    }
    for (const Circle& c : w.nofly) {                                                         // no-fly zones: a red glass tube
        const float cx = (float)c.e, cz = (float)-c.n, r = (float)c.r, H = 16.0f;
        const float pulse = 0.5f + 0.5f * std::sin((float)t * 3.0f);
        glColor4f(1.0f, 0.15f, 0.2f, 0.10f + 0.05f * pulse);
        glBegin(GL_QUAD_STRIP);
        for (int i = 0; i <= 40; ++i) { const float a = 2 * PI_F * i / 40;  glVertex3f(cx + r * std::cos(a), 0, cz + r * std::sin(a));  glVertex3f(cx + r * std::cos(a), H, cz + r * std::sin(a)); }
        glEnd();
        glColor4f(1.0f, 0.25f, 0.30f, 0.85f);  glLineWidth(2);
        for (float y = 0.03f; y <= H; y += 4) ring(cx, y, cz, r, 48);
        glBegin(GL_LINES);  for (int i = 0; i < 12; ++i) { const float a = 2 * PI_F * i / 12;  glVertex3f(cx + r * std::cos(a), 0, cz + r * std::sin(a));  glVertex3f(cx + r * std::cos(a), H, cz + r * std::sin(a)); }  glEnd();
    }
    for (const WindZone& z : w.solid.zones) {                                                 // wind columns: amber rings and arrows that blow along the wind
        const float cx = (float)z.e, cz = (float)-z.n, r = (float)z.r, H = (float)z.h;
        glColor4f(1.0f, 0.65f, 0.15f, 0.8f);  glLineWidth(1.5f);
        for (int k = 0; k <= 3; ++k) ring(cx, std::max(0.03f, H * k / 3), cz, r, 40);
        const float vx = (float)z.vel.y, vy = (float)-z.vel.z, vz = (float)-z.vel.x, sp = std::sqrt(vx * vx + vy * vy + vz * vz);
        if (sp > 1e-3f) {
            glBegin(GL_LINES);
            for (int i = 0; i < 9; ++i) {
                const float px = cx + (hash01(i, 1) * 2 - 1) * r * 0.7f, pz = cz + (hash01(i, 2) * 2 - 1) * r * 0.7f, py = 0.5f + hash01(i, 3) * (H - 1.0f);
                const float ph = std::fmod((float)t * 0.5f + hash01(i, 4), 1.0f), len = 1.6f;                // the arrow slides along the wind and starts again
                const float ox = vx / sp * (ph - 0.5f) * r * 0.8f, oy = vy / sp * (ph - 0.5f) * r * 0.8f, oz = vz / sp * (ph - 0.5f) * r * 0.8f;
                const float ax = px + ox, ay = py + oy, az = pz + oz, bx = ax + vx / sp * len, by = ay + vy / sp * len, bz = az + vz / sp * len;
                glVertex3f(ax, ay, az);  glVertex3f(bx, by, bz);
                const float sx = -vz / sp, sz = vx / sp;                                                     // a side direction for the arrow head
                glVertex3f(bx, by, bz);  glVertex3f(bx - vx / sp * 0.4f + sx * 0.2f, by - vy / sp * 0.4f, bz - vz / sp * 0.4f + sz * 0.2f);
                glVertex3f(bx, by, bz);  glVertex3f(bx - vx / sp * 0.4f - sx * 0.2f, by - vy / sp * 0.4f, bz - vz / sp * 0.4f - sz * 0.2f);
            }
            glEnd();
        }
    }
    glLineWidth(1);  glDisable(GL_LINE_SMOOTH);  glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
}

inline void draw_world(const World& w, bool neon, double t) {
    draw_markings(w, neon, t);
    draw_cylinders(w, neon);
    draw_buildings(w, neon, t);
}

// ---- the flying arena: home, geofence, mission path ----
struct Waypt { double north, east, height; bool land; };
inline void draw_arena(bool neon, double t, double fence_r, double fence_alt, const std::vector<Waypt>& path, int active, bool running, double wp_radius) {
    glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE);  glDepthMask(GL_FALSE);  glEnable(GL_LINE_SMOOTH);
    (void)neon;
    glLineWidth(1.5f);                                                                         // home
    glColor4f(0.30f, 1.0f, 0.65f, 0.9f);  ring(0, 0.04f, 0, 0.8f, 40);  glyph_h(0, 0.04f, 0, 0.3f);
    if (fence_r > 0) {                                                                         // geofence: an amber ring on the ground, posts, a ring at the ceiling
        const float R = (float)fence_r, A = fence_alt > 0 ? (float)fence_alt : 0;
        glColor4f(1.0f, 0.71f, 0.2f, 0.55f);  ring(0, 0.04f, 0, R, 128);
        if (A > 0) {
            ring(0, A, 0, R, 128);
            glBegin(GL_LINES);  for (int i = 0; i < 16; ++i) { const float a = 2 * PI_F * i / 16;  glVertex3f(R * std::cos(a), 0, R * std::sin(a));  glVertex3f(R * std::cos(a), A, R * std::sin(a)); }  glEnd();
        }
    }
    if (!path.empty()) {                                                                       // the mission: poles, rings, and the route
        glLineWidth(2);
        glBegin(GL_LINE_STRIP);
        glColor4f(0.25f, 0.95f, 1.0f, 0.6f);
        glVertex3f(0, 3.0f, 0);                                                                // the route starts where the drone does
        for (const Waypt& p : path) glVertex3f((float)p.east, (float)p.height, (float)-p.north);
        glEnd();
        for (size_t i = 0; i < path.size(); ++i) {
            const Waypt& p = path[i];
            const bool cur = running && (int)i == active;
            const float x = (float)p.east, y = (float)p.height, z = (float)-p.north, pulse = 0.6f + 0.4f * std::sin((float)t * 5.0f);
            if (cur) glColor4f(0.30f, 1.0f, 0.65f, 0.6f + 0.4f * pulse);  else if (p.land) glColor4f(1.0f, 0.71f, 0.2f, 0.9f);  else glColor4f(0.25f, 0.95f, 1.0f, 0.85f);
            glBegin(GL_LINES);  glVertex3f(x, 0, z);  glVertex3f(x, y, z);  glEnd();
            ring(x, y, z, (float)wp_radius, 32);  ring(x, 0.04f, z, (float)wp_radius, 32);
            const float d = 0.45f;                                                              // a diamond at the point
            glBegin(GL_LINE_LOOP);  glVertex3f(x - d, y, z);  glVertex3f(x, y + d, z);  glVertex3f(x + d, y, z);  glVertex3f(x, y - d, z);  glEnd();
            glBegin(GL_LINE_LOOP);  glVertex3f(x, y, z - d);  glVertex3f(x, y + d, z);  glVertex3f(x, y, z + d);  glVertex3f(x, y - d, z);  glEnd();
        }
    }
    glLineWidth(1);  glDisable(GL_LINE_SMOOTH);  glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
}

// ---- rain: streaks that fall around the camera (a picture only) ----
inline void rain(const World& w, bool neon, double t, float cam_x, float cam_z) {
    if (w.rain <= 0.001) return;
    const int n = (int)(1400 * w.rain);
    glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);  glDepthMask(GL_FALSE);
    if (neon) glColor4f(0.35f, 0.9f, 1.0f, 0.35f); else glColor4f(0.75f, 0.80f, 0.88f, 0.35f);
    glBegin(GL_LINES);
    for (int i = 0; i < n; ++i) {
        const float px = cam_x - 14 + 28 * hash01(i, 1), pz = cam_z - 14 + 28 * hash01(i, 2);
        const float py = 16.0f * (1.0f - std::fmod(hash01(i, 3) + (float)t * (0.9f + 0.4f * hash01(i, 4)), 1.0f));
        glVertex3f(px, py, pz);  glVertex3f(px + 0.05f, py + 0.7f, pz);
    }
    glEnd();
    glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
}

}  // namespace wd
