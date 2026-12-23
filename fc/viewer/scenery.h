// viewer/scenery.h: draws the OpenStreetMap scenery of libs/scenery.h in the realistic view (piece L2).
#pragma once
#include <GLFW/glfw3.h>
#include <cmath>
#include "../libs/scenery.h"
#include "drone_hd.h"

namespace hd {

// cut a simple polygon into triangles ("ear clipping"); calls tri(a, b, c) for each
template <class F> inline void triangulate(const std::vector<Pt>& p, F tri) {
    std::vector<int> v;
    double area = 0;
    for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++) area += p[j].e * p[i].n - p[i].e * p[j].n;
    for (size_t i = 0; i < p.size(); ++i) v.push_back(area >= 0 ? (int)i : (int)(p.size() - 1 - i));
    auto cr = [&](int a, int b, int c) { return (p[b].e - p[a].e) * (p[c].n - p[a].n) - (p[b].n - p[a].n) * (p[c].e - p[a].e); };
    int guard = 0;
    for (size_t i = 0; v.size() > 3 && guard < 4000; ++guard) {
        const int a = v[(i + v.size() - 1) % v.size()], b = v[i % v.size()], c = v[(i + 1) % v.size()];
        bool ear = cr(a, b, c) > 0;
        for (int q : v) if (ear && q != a && q != b && q != c && cr(a, b, q) >= 0 && cr(b, c, q) >= 0 && cr(c, a, q) >= 0) ear = false;
        if (ear) { tri(p[a], p[b], p[c]);  v.erase(v.begin() + (long)(i % v.size())); }
        else ++i;
    }
    if (v.size() == 3) tri(p[v[0]], p[v[1]], p[v[2]]);
}

inline void flat(const Area& a, float y) {
    glBegin(GL_TRIANGLES);  glNormal3f(0, 1, 0);
    triangulate(a.p, [&](Pt x, Pt b, Pt c) { glVertex3f((float)x.e, y, (float)-x.n);  glVertex3f((float)b.e, y, (float)-b.n);  glVertex3f((float)c.e, y, (float)-c.n); });
    glEnd();
}

inline void road(const Area& a, float width, float y) {
    for (size_t i = 0; i < a.p.size(); ++i) {                      // a round joint at every point
        const float x = (float)a.p[i].e, z = (float)-a.p[i].n;
        glBegin(GL_TRIANGLE_FAN);  glNormal3f(0, 1, 0);  glVertex3f(x, y, z);
        for (int k = 0; k <= 14; ++k) { const float t = 6.2831853f * k / 14;  glVertex3f(x + 0.5f * width * std::cos(t), y, z + 0.5f * width * std::sin(t)); }
        glEnd();
    }
    glBegin(GL_QUADS);  glNormal3f(0, 1, 0);
    for (size_t i = 0; i + 1 < a.p.size(); ++i) {
        const float x0 = (float)a.p[i].e, z0 = (float)-a.p[i].n, x1 = (float)a.p[i + 1].e, z1 = (float)-a.p[i + 1].n;
        const float len = std::hypot(x1 - x0, z1 - z0);
        if (len < 1e-3f) continue;
        const float sx = -(z1 - z0) / len * width * 0.5f, sz = (x1 - x0) / len * width * 0.5f;
        glVertex3f(x0 + sx, y, z0 + sz);  glVertex3f(x1 + sx, y, z1 + sz);  glVertex3f(x1 - sx, y, z1 - sz);  glVertex3f(x0 - sx, y, z0 - sz);
    }
    glEnd();
}

inline void scenery_ground(const Scenery& s) {
    hdm::mat(0.20f, 0.36f, 0.10f, 0.95f, 0.0f, hdm::LEAVES);   for (const Area& a : s.green) flat(a, 0.002f);
    hdm::mat(0.07f, 0.20f, 0.27f, 0.08f, 0.5f, hdm::WATER);    for (const Area& a : s.water) flat(a, 0.005f);
    hdm::mat(0.62f, 0.60f, 0.56f, 0.9f, 0.0f, hdm::ROAD);      for (const Area& a : s.roads) road(a, (float)a.size + 1.6f, 0.008f);     // pavement
    hdm::mat(0.19f, 0.20f, 0.21f, 0.9f, 0.0f, hdm::ROAD);      for (const Area& a : s.roads) road(a, (float)a.size, 0.011f);
    hdm::mat(0.92f, 0.90f, 0.82f, 0.8f);                       for (const Area& a : s.roads) if (a.size >= 6) road(a, 0.16f, 0.014f);   // centre line
}

inline void scenery_buildings(const Scenery& s) {
    static const float pal[6][3] = {{0.82f, 0.77f, 0.68f}, {0.70f, 0.42f, 0.30f}, {0.88f, 0.86f, 0.82f}, {0.60f, 0.66f, 0.72f}, {0.86f, 0.68f, 0.46f}, {0.72f, 0.70f, 0.66f}};
    for (size_t k = 0; k < s.houses.size(); ++k) {
        const Area& a = s.houses[k];
        const float* c = pal[k % 6];  const float h = (float)a.size;
        double area = 0;
        for (size_t i = 0, j = a.p.size() - 1; i < a.p.size(); j = i++) area += a.p[j].e * a.p[i].n - a.p[i].e * a.p[j].n;
        const float out = area >= 0 ? 1.0f : -1.0f;                                       // which side of each wall is outside
        hdm::mat(c[0], c[1], c[2], 0.85f, 0.0f, hdm::FACADE);
        glBegin(GL_QUADS);
        for (size_t i = 0, j = a.p.size() - 1; i < a.p.size(); j = i++) {
            const float x0 = (float)a.p[j].e, z0 = (float)-a.p[j].n, x1 = (float)a.p[i].e, z1 = (float)-a.p[i].n, len = std::hypot(x1 - x0, z1 - z0);
            if (len < 1e-3f) continue;
            glNormal3f(-(z1 - z0) / len * out, 0, (x1 - x0) / len * out);
            glVertex3f(x0, 0, z0);  glVertex3f(x1, 0, z1);  glVertex3f(x1, h, z1);  glVertex3f(x0, h, z0);
        }
        glEnd();
        hdm::mat(c[0] * 0.45f, c[1] * 0.42f, c[2] * 0.40f, 0.9f, 0.0f, hdm::ROAD);
        flat(a, h);
    }
}

}  // namespace hd
