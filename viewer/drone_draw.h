// drone_draw.h: draws the drone in whichever look is chosen. The built-in solid looks live in drone_model.h;
// this file adds the REAL MESH look: the PX4 x500 (frame, motors, propellers from .glb files) drawn with the lighting shader of glb_model.h.
#pragma once
#include "glb_model.h"          // first: it switches on the shader functions before the OpenGL headers are read
#include "drone_model.h"

#ifndef ASSET_DIR
#define ASSET_DIR "assets/models"
#endif

namespace dd {

struct X500 {
    glb::Model body, ccw, cw;
    bool ready = false, tried = false;  std::string error;
    static constexpr double HUB = 0.174, HUB_UP = 0.06, SPACING = 2 * HUB;      // rotor hubs sit at (+-0.174, +-0.174, 0.06) in the model's frame
    bool load() {
        if (tried) return ready;
        tried = true;
        const std::string dir = ASSET_DIR;
        if (!glb::load(dir + "/x500_body.glb", body, error) || !glb::load(dir + "/x500_rotor_ccw.glb", ccw, error) || !glb::load(dir + "/x500_rotor_cw.glb", cw, error)) return false;
        if (!glb::shader().build()) { error = "shader: " + glb::shader().log;  return false; }
        glb::upload(body);  glb::upload(ccw);  glb::upload(cw);
        ready = true;  return true;
    }
};
inline X500& x500() { static X500 x;  return x; }

// The model frame of the mesh is x forward, y LEFT, z up. Our body frame is x forward, y RIGHT, z DOWN, so (x, y, z) -> (x, -y, -z), then to the GL axes.
inline void model_matrix(Vec3 pos_ned, Quat q, double sc, double lift, GLdouble M[16]) {
    const Vec3 axis[3] = {{1, 0, 0}, {0, -1, 0}, {0, 0, -1}};
    for (int i = 0; i < 3; ++i) {
        const GlPoint g = ned_to_gl(rotate(q, axis[i]));
        M[4 * i] = g.x * sc;  M[4 * i + 1] = g.y * sc;  M[4 * i + 2] = g.z * sc;  M[4 * i + 3] = 0;
    }
    const GlPoint t = ned_to_gl(pos_ned);
    M[12] = t.x;  M[13] = t.y + lift;  M[14] = t.z;  M[15] = 1;
}

inline void draw_x500(const dm::Rig& G, Vec3 pos_ned, Quat q) {
    X500& X = x500();
    const double sc = dm::nearest_spacing(G) / X500::SPACING, lift = -X.body.lo[2] * sc;
    // the shadow: a dark disc straight below
    const GlPoint g = ned_to_gl(pos_ned);
    const float height = std::max(0.0f, g.y), rad = (float)(0.55 * X500::SPACING * sc) * (1.0f + 0.25f * height), al = 0.30f / (1.0f + 0.5f * height);
    glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);  glDepthMask(GL_FALSE);
    glColor4f(0, 0, 0, al);  glBegin(GL_TRIANGLE_FAN);  glVertex3f(g.x, 0.004f, g.z);
    for (int i = 0; i <= 32; ++i) { const float t = 6.2831853f * i / 32;  glVertex3f(g.x + rad * std::cos(t), 0.004f, g.z + rad * std::sin(t)); }
    glEnd();
    glDepthMask(GL_TRUE);  glDisable(GL_BLEND);

    const float sun[3] = {0.45f, 1.0f, 0.55f};
    glEnable(GL_DEPTH_TEST);
    if (!glb::begin(sun)) return;
    GLdouble M[16];  model_matrix(pos_ned, q, sc, lift, M);
    glMatrixMode(GL_MODELVIEW);  glPushMatrix();  glMultMatrixd(M);
    glb::draw(X.body);
    for (int i = 0; i < 4; ++i) {
        glPushMatrix();
        glTranslated(G.mx[i] / sc, -G.my[i] / sc, X500::HUB_UP);
        glRotated(-G.angle[i] * 180.0 / 3.14159265358979, 0, 0, 1);          // our angle grows clockwise from above; the mesh frame is counter-clockwise
        glb::draw(G.spin[i] > 0 ? X.ccw : X.cw);
        glPopMatrix();
    }
    glPopMatrix();
    glb::end();

    // a fast propeller blurs: a see-through disc over each one
    dm::Ctx C;  C.pos = pos_ned;  C.q = q;  C.sc = sc;  C.lift = lift;
    glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);  glDepthMask(GL_FALSE);
    for (int i = 0; i < 4; ++i) {
        const float a = (float)std::min(0.30, 0.30 * G.w[i] / 200.0);
        if (a > 0.02f) dm::blur_disc(C, G.mx[i] / sc, G.my[i] / sc, X500::HUB_UP + 0.002, 0.146, dm::Rgb{0.12f, 0.12f, 0.13f}, a);
    }
    glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
}

// The one call the viewers use.
inline void draw_any(int model, int theme, const dm::Rig& G, Vec3 pos_ned, Quat q) {
    if (model == dm::X500) {
        if (x500().load()) { draw_x500(G, pos_ned, q);  return; }
        static bool said = false;
        if (!said) { std::fprintf(stderr, "X500 mesh look not available (%s); drawing the camera drone instead\n", x500().error.c_str());  said = true; }
        model = dm::CAMERA;
    }
    dm::draw_model(model, theme, G, pos_ned, q);
}

}  // namespace dd
