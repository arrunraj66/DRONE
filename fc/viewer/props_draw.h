// props_draw.h: draws the movable props of props.h (piece 49) in both styles. Colours tell the kind of motion at a glance:
//   still = magenta (neon) / orange (daylight)    driven = amber / yellow    moving on its own = lime / green    not solid = fainter
// The selected one pulses and gets a bounding box and a beam up to the sky. A driven one shows its heading as an arrow.
// Viewer axes: x east, y up, z = -north.
#pragma once
#include <vector>
#include "props.h"
#include "world_draw.h"

namespace wd {

inline void prop_colour(const Prop& p, bool neon, float* c) {                         // r, g, b
    if (p.motion == PropMotion::Driven)                               { const float v[3] = {1.0f, neon ? 0.80f : 0.82f, neon ? 0.15f : 0.10f};  c[0] = v[0]; c[1] = v[1]; c[2] = v[2]; }
    else if (p.motion != PropMotion::Still)                           { const float v[3] = {neon ? 0.45f : 0.25f, neon ? 1.0f : 0.72f, neon ? 0.30f : 0.22f};  c[0] = v[0]; c[1] = v[1]; c[2] = v[2]; }
    else                                                              { const float v[3] = {neon ? 1.0f : 0.95f, neon ? 0.30f : 0.50f, neon ? 0.90f : 0.12f};  c[0] = v[0]; c[1] = v[1]; c[2] = v[2]; }
}

inline void wire_box(float x0, float x1, float z0, float z1, float y0, float y1) {
    glBegin(GL_LINES);
    const float xs[2] = {x0, x1}, zs[2] = {z0, z1}, ys[2] = {y0, y1};
    for (int i = 0; i < 2; ++i) for (int j = 0; j < 2; ++j) { glVertex3f(xs[i], y0, zs[j]);  glVertex3f(xs[i], y1, zs[j]); }
    for (int k = 0; k < 2; ++k) {
        glVertex3f(x0, ys[k], z0);  glVertex3f(x1, ys[k], z0);  glVertex3f(x1, ys[k], z0);  glVertex3f(x1, ys[k], z1);
        glVertex3f(x1, ys[k], z1);  glVertex3f(x0, ys[k], z1);  glVertex3f(x0, ys[k], z1);  glVertex3f(x0, ys[k], z0);
    }
    glEnd();
}

inline void lit_box(float x0, float x1, float z0, float z1, float y0, float y1, const float* c) {
    glColor3fv(c);
    glBegin(GL_QUADS);
    glNormal3f(0, 0, -1);  glVertex3f(x1, y0, z0);  glVertex3f(x0, y0, z0);  glVertex3f(x0, y1, z0);  glVertex3f(x1, y1, z0);
    glNormal3f(1, 0, 0);   glVertex3f(x1, y0, z1);  glVertex3f(x1, y0, z0);  glVertex3f(x1, y1, z0);  glVertex3f(x1, y1, z1);
    glNormal3f(0, 0, 1);   glVertex3f(x0, y0, z1);  glVertex3f(x1, y0, z1);  glVertex3f(x1, y1, z1);  glVertex3f(x0, y1, z1);
    glNormal3f(-1, 0, 0);  glVertex3f(x0, y0, z0);  glVertex3f(x0, y0, z1);  glVertex3f(x0, y1, z1);  glVertex3f(x0, y1, z0);
    glNormal3f(0, 1, 0);   glVertex3f(x0, y1, z0);  glVertex3f(x1, y1, z0);  glVertex3f(x1, y1, z1);  glVertex3f(x0, y1, z1);
    glEnd();
}

inline void day_light_on(const World& w) {
    const Sun sun = sun_at(w.time_h);
    const float light_dir[4] = {sun.dir[0], sun.dir[1], sun.dir[2], 0}, day = sun.daylight, amb = 0.22f + 0.30f * day, dif = 0.10f + 0.80f * day;
    const float la[4] = {amb, amb, amb * 1.1f, 1}, ld[4] = {dif, dif * 0.97f, dif * 0.9f, 1};
    glEnable(GL_LIGHTING);  glEnable(GL_LIGHT0);  glEnable(GL_COLOR_MATERIAL);  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);  glEnable(GL_NORMALIZE);
    glLightfv(GL_LIGHT0, GL_POSITION, light_dir);  glLightfv(GL_LIGHT0, GL_AMBIENT, la);  glLightfv(GL_LIGHT0, GL_DIFFUSE, ld);
}
inline void day_light_off() { glDisable(GL_LIGHTING);  glDisable(GL_COLOR_MATERIAL); }

inline void draw_props(const std::vector<Prop>& ps, int selected, bool neon, double t, const World& w) {
    if (ps.empty()) return;
    const float pulse = 0.6f + 0.4f * std::sin((float)t * 6.0f);
    // 1) the lit solid shapes (daylight style), drawn first with the lights on
    if (!neon) {
        day_light_on(w);
        for (const Prop& p : ps) {
            if (p.kind == PropKind::Pad) continue;
            float c[3];  prop_colour(p, false, c);
            if (!p.solid) { c[0] = 0.5f + 0.5f * c[0];  c[1] = 0.5f + 0.5f * c[1];  c[2] = 0.5f + 0.5f * c[2]; }          // a picture only: paler
            const float x = (float)p.e, z = (float)-p.n, h = (float)p.h;
            if (p.kind == PropKind::Box) lit_box(x - (float)p.b / 2, x + (float)p.b / 2, z - (float)p.a / 2, z + (float)p.a / 2, 0, h, c);
            else if (p.kind == PropKind::Cyl) { glColor3fv(c);  solid_cyl(x, z, (float)p.a, 0, h);  glNormal3f(0, 1, 0);
                glBegin(GL_TRIANGLE_FAN);  glVertex3f(x, h, z);  for (int i = 0; i <= 16; ++i) { const float a = 2 * PI_F * i / 16;  glVertex3f(x + (float)p.a * std::cos(a), h, z + (float)p.a * std::sin(a)); }  glEnd(); }
            else {                                                                                              // a pole in 1 m bands, red and white like a survey pole
                for (int k = 0; k < (int)std::ceil(h); ++k) {
                    const float y0 = (float)k, y1 = std::min(h, y0 + 1.0f);
                    if (k % 2 == 0) glColor3f(0.9f, 0.15f, 0.12f);  else glColor3f(0.95f, 0.95f, 0.95f);
                    solid_cyl(x, z, (float)std::max(0.03, p.a), y0, y1, 10);
                }
            }
        }
        day_light_off();
    }
    // 2) lines, glow, pads and markers (both styles)
    glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, neon ? GL_ONE : GL_ONE_MINUS_SRC_ALPHA);  glDepthMask(GL_FALSE);  glEnable(GL_LINE_SMOOTH);
    for (size_t i = 0; i < ps.size(); ++i) {
        const Prop& p = ps[i];
        const bool sel = (int)i == selected;
        float c[3];  prop_colour(p, neon, c);
        const float x = (float)p.e, z = (float)-p.n, h = (float)p.h, base_alpha = p.solid ? 0.95f : 0.45f;
        glLineWidth(sel ? 3.0f : 1.6f);
        if (p.kind == PropKind::Pad) {
            const float r = (float)p.a;
            glColor4f(c[0], c[1], c[2], neon ? 0.16f : 0.55f);
            glBegin(GL_TRIANGLE_FAN);  glVertex3f(x, 0.02f, z);  for (int k = 0; k <= 40; ++k) { const float a = 2 * PI_F * k / 40;  glVertex3f(x + r * std::cos(a), 0.02f, z + r * std::sin(a)); }  glEnd();
            glColor4f(neon ? c[0] : 1, neon ? c[1] : 1, neon ? c[2] : 1, 0.95f);
            ring(x, 0.03f, z, r, 48);  ring(x, 0.03f, z, r * 0.55f, 36);
            glBegin(GL_LINES);  glVertex3f(x - r, 0.03f, z);  glVertex3f(x + r, 0.03f, z);  glVertex3f(x, 0.03f, z - r);  glVertex3f(x, 0.03f, z + r);  glEnd();
        } else if (neon) {
            glColor4f(c[0], c[1], c[2], base_alpha);
            if (p.kind == PropKind::Box) {
                const float hx = (float)p.b / 2, hz = (float)p.a / 2;
                glColor4f(c[0], c[1], c[2], 0.12f * base_alpha);                                               // a faint glass body
                glBegin(GL_QUADS);
                glVertex3f(x - hx, 0, z - hz);  glVertex3f(x + hx, 0, z - hz);  glVertex3f(x + hx, h, z - hz);  glVertex3f(x - hx, h, z - hz);
                glVertex3f(x + hx, 0, z - hz);  glVertex3f(x + hx, 0, z + hz);  glVertex3f(x + hx, h, z + hz);  glVertex3f(x + hx, h, z - hz);
                glVertex3f(x + hx, 0, z + hz);  glVertex3f(x - hx, 0, z + hz);  glVertex3f(x - hx, h, z + hz);  glVertex3f(x + hx, h, z + hz);
                glVertex3f(x - hx, 0, z + hz);  glVertex3f(x - hx, 0, z - hz);  glVertex3f(x - hx, h, z - hz);  glVertex3f(x - hx, h, z + hz);
                glVertex3f(x - hx, h, z - hz);  glVertex3f(x + hx, h, z - hz);  glVertex3f(x + hx, h, z + hz);  glVertex3f(x - hx, h, z + hz);
                glEnd();
                glColor4f(c[0], c[1], c[2], base_alpha);
                wire_box(x - hx, x + hx, z - hz, z + hz, 0, h);
            } else {
                const float r = (float)std::max(0.03, p.a);
                for (float y = 0; y <= h + 0.001f; y += p.kind == PropKind::Pole ? 1.0f : std::max(0.25f, h / 4)) ring(x, y, z, r, 16);
                glBegin(GL_LINES);  for (int k = 0; k < 6; ++k) { const float a = 2 * PI_F * k / 6;  glVertex3f(x + r * std::cos(a), 0, z + r * std::sin(a));  glVertex3f(x + r * std::cos(a), h, z + r * std::sin(a)); }  glEnd();
                if (p.kind == PropKind::Pole) { glLineWidth(1.5f);  glBegin(GL_LINES);                       // a long tick every 5 m: easy to read a height off the pole
                    for (int m = 5; m <= (int)h; m += 5) { glVertex3f(x - 0.4f, (float)m, z);  glVertex3f(x + 0.4f, (float)m, z); }  glEnd(); }
            }
        }
        if (p.motion == PropMotion::Circle) { glColor4f(c[0], c[1], c[2], 0.25f);  glLineWidth(1.2f);  ring((float)p.ce, 0.05f, (float)-p.cn, (float)p.reach, 96); }          // its track
        if (p.motion == PropMotion::Line) {
            glColor4f(c[0], c[1], c[2], 0.25f);  glLineWidth(1.2f);  glBegin(GL_LINES);
            const float dn = (float)std::cos(p.dir) * (float)p.reach, de = (float)std::sin(p.dir) * (float)p.reach;
            glVertex3f((float)p.ce - de, 0.05f, (float)-p.cn + dn);  glVertex3f((float)p.ce + de, 0.05f, (float)-p.cn - dn);  glEnd();
        }
        if (p.motion == PropMotion::Driven) {                                                                    // heading arrow, above the thing
            const float top = p.kind == PropKind::Pad ? 0.1f : h + 0.25f, len = (float)std::max(p.a, p.b) + 0.9f;
            const float dx = (float)std::sin(p.dir), dz = (float)-std::cos(p.dir), sx = -dz, sz = dx;
            glColor4f(c[0], c[1], c[2], 1);  glLineWidth(2.5f);
            glBegin(GL_LINES);
            glVertex3f(x, top, z);  glVertex3f(x + dx * len, top, z + dz * len);
            glVertex3f(x + dx * len, top, z + dz * len);  glVertex3f(x + dx * (len - 0.45f) + sx * 0.25f, top, z + dz * (len - 0.45f) + sz * 0.25f);
            glVertex3f(x + dx * len, top, z + dz * len);  glVertex3f(x + dx * (len - 0.45f) - sx * 0.25f, top, z + dz * (len - 0.45f) - sz * 0.25f);
            glEnd();
        }
        if (sel) {                                                                                               // the selected one: a pulsing box around it and a beam up
            const float R = (float)std::max(p.a, p.kind == PropKind::Box ? p.b : p.a) / (p.kind == PropKind::Box ? 2.0f : 1.0f) + 0.25f, Hs = p.kind == PropKind::Pad ? 0.3f : h + 0.25f;
            glColor4f(1, 1, 1, 0.5f + 0.5f * pulse);  glLineWidth(2.0f);
            wire_box(x - R, x + R, z - R, z + R, 0, Hs);
            glColor4f(1, 1, 1, 0.25f * pulse);  glBegin(GL_LINES);  glVertex3f(x, Hs, z);  glVertex3f(x, 60, z);  glEnd();
        }
    }
    glLineWidth(1);  glDisable(GL_LINE_SMOOTH);  glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
}

}  // namespace wd
