// neon.h: the "holographic" look of the 3D scene: a near-black sky with a teal horizon glow, a glowing grid that fades with distance,
// and a beacon under the drone (a dashed beam to the ground and pulsing rings). Only pictures: nothing here touches the physics.
#pragma once
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include "frames.h"
#include "vec3.h"

namespace neon {

struct Rgb { float r = 0.10f, g = 0.80f, b = 0.95f; };      // the colour of the grid and the beacon: the interface accent sets it
inline Rgb& tint() { static Rgb t;  return t; }

inline void sky() {                                      // a flat gradient behind everything, drawn like dm::draw_sky()
    glDisable(GL_DEPTH_TEST);  glDisable(GL_LIGHTING);
    glMatrixMode(GL_PROJECTION);  glPushMatrix();  glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);   glPushMatrix();  glLoadIdentity();
    glBegin(GL_QUADS);
    glColor3f(0.004f, 0.010f, 0.028f);  glVertex2f(-1, 1);  glVertex2f(1, 1);              // top: almost black blue
    glColor3f(0.010f, 0.095f, 0.140f);  glVertex2f(1, -0.1f);  glVertex2f(-1, -0.1f);      // a little below the middle: the teal glow of the horizon
    glEnd();
    glBegin(GL_QUADS);                                   // below the horizon: back to dark, so the grid floats in a void
    glColor3f(0.010f, 0.095f, 0.140f);  glVertex2f(-1, -0.1f);  glVertex2f(1, -0.1f);
    glColor3f(0.002f, 0.010f, 0.020f);  glVertex2f(1, -1);  glVertex2f(-1, -1);
    glEnd();
    glPopMatrix();  glMatrixMode(GL_PROJECTION);  glPopMatrix();  glMatrixMode(GL_MODELVIEW);
    glEnable(GL_DEPTH_TEST);
}

// Grid lines every metre (a brighter one every 5 m), faded out with the distance from (cx, cz) so there is no hard edge.
inline void grid(float cx, float cz, float radius = 45.0f) {
    glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE);  glDepthMask(GL_FALSE);
    glEnable(GL_LINE_SMOOTH);
    const int i0x = (int)std::floor(cx - radius), i1x = (int)std::ceil(cx + radius), i0z = (int)std::floor(cz - radius), i1z = (int)std::ceil(cz + radius);
    auto fade = [&](float x, float z) { const float r = std::hypot(x - cx, z - cz) / radius;  return r >= 1 ? 0.0f : (1 - r) * (1 - r); };
    for (int pass = 0; pass < 2; ++pass) {               // pass 0: the thin lines, pass 1: the major lines
        glLineWidth(pass ? 2.0f : 1.0f);
        const float base = pass ? 0.55f : 0.17f;
        glBegin(GL_LINES);
        for (int i = i0x; i <= i1x; ++i) {
            if ((i % 5 == 0) != (pass == 1)) continue;
            for (float z = (float)i0z; z < (float)i1z; z += 2) {
                glColor4f(tint().r, tint().g, tint().b, base * fade((float)i, z));      glVertex3f((float)i, 0, z);
                glColor4f(tint().r, tint().g, tint().b, base * fade((float)i, z + 2));  glVertex3f((float)i, 0, z + 2);
            }
        }
        for (int j = i0z; j <= i1z; ++j) {
            if ((j % 5 == 0) != (pass == 1)) continue;
            for (float x = (float)i0x; x < (float)i1x; x += 2) {
                glColor4f(tint().r, tint().g, tint().b, base * fade(x, (float)j));      glVertex3f(x, 0, (float)j);
                glColor4f(tint().r, tint().g, tint().b, base * fade(x + 2, (float)j));  glVertex3f(x + 2, 0, (float)j);
            }
        }
        glEnd();
    }
    glLineWidth(1);  glDisable(GL_LINE_SMOOTH);
    glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
}

// The world axes at the origin as three thin glowing lines (red east, green up, blue north), and a landing pad ring at the start point.
inline void origin_marks(double t) {
    glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE);  glDepthMask(GL_FALSE);
    glLineWidth(2);
    glBegin(GL_LINES);
    glColor4f(1.0f, 0.25f, 0.30f, 0.8f);  glVertex3f(0, 0.01f, 0);  glVertex3f(2, 0.01f, 0);
    glColor4f(0.30f, 1.0f, 0.65f, 0.8f);  glVertex3f(0, 0.01f, 0);  glVertex3f(0, 2, 0);
    glColor4f(0.35f, 0.55f, 1.0f, 0.8f);  glVertex3f(0, 0.01f, 0);  glVertex3f(0, 0.01f, -2);
    glEnd();
    glBegin(GL_LINE_LOOP);                               // the pad
    glColor4f(0.25f, 0.95f, 1.0f, 0.55f);
    for (int k = 0; k < 64; ++k) { const float a = 6.2831853f * k / 64;  glVertex3f(0.6f * std::cos(a), 0.01f, 0.6f * std::sin(a)); }
    glEnd();
    (void)t;
    glLineWidth(1);  glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
}

// Under the drone: a dashed beam down to the ground and two rings that breathe (t = seconds). The beam turns amber when the drone is close to the ground.
inline void beacon(Vec3 pos_ned, double t) {
    const GlPoint g = ned_to_gl(pos_ned);
    const float h = std::max(0.0f, g.y);
    const bool low = h < 0.6f;
    const float cr = low ? 1.0f : tint().r, cg = low ? 0.71f : tint().g, cb = low ? 0.20f : tint().b;
    glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE);  glDepthMask(GL_FALSE);
    glEnable(GL_LINE_SMOOTH);
    glLineWidth(1.5f);
    glBegin(GL_LINES);                                   // dashes 10 cm long every 20 cm, running down the beam
    const float phase = (float)std::fmod(t * 0.4, 0.2);
    for (float y = phase; y < h; y += 0.2f) {
        const float y2 = std::min(h, y + 0.1f);
        glColor4f(cr, cg, cb, 0.15f + 0.45f * (1 - y / std::max(h, 0.01f)));  glVertex3f(g.x, y, g.z);
        glColor4f(cr, cg, cb, 0.15f + 0.45f * (1 - y2 / std::max(h, 0.01f)));  glVertex3f(g.x, y2, g.z);
    }
    glEnd();
    for (int ring = 0; ring < 2; ++ring) {
        const float k = (float)std::fmod(t * 0.5 + ring * 0.5, 1.0);            // 0..1: the ring grows and fades
        const float r = 0.15f + 0.55f * k;
        glBegin(GL_LINE_LOOP);
        glColor4f(cr, cg, cb, 0.8f * (1 - k));
        for (int j = 0; j < 48; ++j) { const float a = 6.2831853f * j / 48;  glVertex3f(g.x + r * std::cos(a), 0.012f, g.z + r * std::sin(a)); }
        glEnd();
    }
    glBegin(GL_LINES);                                   // a small cross on the spot right under the drone
    glColor4f(cr, cg, cb, 0.9f);
    glVertex3f(g.x - 0.08f, 0.012f, g.z);  glVertex3f(g.x + 0.08f, 0.012f, g.z);
    glVertex3f(g.x, 0.012f, g.z - 0.08f);  glVertex3f(g.x, 0.012f, g.z + 0.08f);
    glEnd();
    glLineWidth(1);  glDisable(GL_LINE_SMOOTH);
    glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
}

}  // namespace neon
