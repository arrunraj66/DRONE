// drone_draw.h: draws the drone in whichever look is chosen. The built-in solid looks live in drone_model.h;
// this file adds the REAL MESH look: the PX4 x500 (frame, motors, propellers from .glb files) drawn with the lighting shader of glb_model.h.
#pragma once
#include "glb_model.h"          // first: it switches on the shader functions before the OpenGL headers are read
#include "drone_model.h"
#include "drone_hd.h"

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

// The PX4 Vision (a futuristic look: dark carbon frame, GPS mast, cyan propellers). Same idea as the X500, but its hubs are not on a square:
// they sit at (+-0.0935, +-0.107, 0.03) in the model frame (x forward, y left, z up), so they are placed from this table, not from the rig.
struct Vision {
    glb::Model body, ccw, cw;
    bool ready = false, tried = false;  std::string error;
    static constexpr double HX = 0.0935, HY = 0.107, HUB_UP = 0.03, SPACING = HX + HY, R = 0.078;     // SPACING = the mean hub-to-hub distance (2*HX + 2*HY)/2
    bool load() {
        if (tried) return ready;
        tried = true;
        const std::string dir = ASSET_DIR;
        if (!glb::load(dir + "/px4vision_body.glb", body, error) || !glb::load(dir + "/px4vision_prop_ccw.glb", ccw, error) || !glb::load(dir + "/px4vision_prop_cw.glb", cw, error)) return false;
        if (!glb::shader().build()) { error = "shader: " + glb::shader().log;  return false; }
        glb::upload(body);  glb::upload(ccw);  glb::upload(cw);
        ready = true;  return true;
    }
};
inline Vision& vision() { static Vision x;  return x; }

// One rotor of a mesh look: where its hub is in the model frame, and which rig motor spins it (so the speed and direction are the simulator's).
struct Hub { double x, y, z;  int motor; };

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

inline void draw_mesh(const dm::Rig& G, Vec3 pos_ned, Quat q, const glb::Model& body, const glb::Model& ccw, const glb::Model& cw,
                      const Hub (&hub)[4], double spacing, double prop_r, bool glow) {
    const double sc = dm::nearest_spacing(G) / spacing, lift = -body.lo[2] * sc;
    const float sun[3] = {0.45f, 1.0f, 0.55f};

    // The shadow: the drone's own triangles, flattened onto the ground along the sun's direction.
    // Point (x, y, z) slides along the sun ray down to the ground height h:  x' = x - (lx/ly)(y - h),  z' = z - (lz/ly)(y - h),  y' = h.
    // The stencil makes every ground pixel darken only ONCE, even where several triangles overlap, so the shadow is an even soft-grey shape.
    {
        const double h = 0.004, kx = sun[0] / sun[1], kz = sun[2] / sun[1];
        const GLdouble Sh[16] = {1, 0, 0, 0,   -kx, 0, -kz, 0,   0, 0, 1, 0,   kx * h, h, kz * h, 1};
        GLdouble M[16];  model_matrix(pos_ned, q, sc, lift, M);
        glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);  glDepthMask(GL_FALSE);
        glClear(GL_STENCIL_BUFFER_BIT);  glEnable(GL_STENCIL_TEST);  glStencilFunc(GL_EQUAL, 0, 0xFF);  glStencilOp(GL_KEEP, GL_KEEP, GL_INCR);
        glColor4f(0.02f, 0.03f, 0.02f, 0.42f);
        glMatrixMode(GL_MODELVIEW);  glPushMatrix();  glMultMatrixd(Sh);  glMultMatrixd(M);
        glb::draw_flat(body);
        for (int i = 0; i < 4; ++i) {
            const int m = hub[i].motor;
            glPushMatrix();
            glTranslated(hub[i].x, hub[i].y, hub[i].z);
            glRotated(-G.angle[m] * 180.0 / 3.14159265358979, 0, 0, 1);
            glb::draw_flat(G.spin[m] > 0 ? ccw : cw);
            glPopMatrix();
        }
        glPopMatrix();
        glDisable(GL_STENCIL_TEST);  glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
    }

    glEnable(GL_DEPTH_TEST);
    if (!glb::begin(sun)) return;
    GLdouble M[16];  model_matrix(pos_ned, q, sc, lift, M);
    glMatrixMode(GL_MODELVIEW);  glPushMatrix();  glMultMatrixd(M);
    glb::draw(body);
    for (int i = 0; i < 4; ++i) {
        const int m = hub[i].motor;
        glPushMatrix();
        glTranslated(hub[i].x, hub[i].y, hub[i].z);
        glRotated(-G.angle[m] * 180.0 / 3.14159265358979, 0, 0, 1);          // our angle grows clockwise from above; the mesh frame is counter-clockwise
        glb::draw(G.spin[m] > 0 ? ccw : cw);
        glPopMatrix();
    }
    glPopMatrix();
    glb::end();

    // a fast propeller blurs: a soft see-through ring over each one (clear at the hub, densest about two thirds out, fading to nothing at the tip)
    glDisable(GL_LIGHTING);  glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);  glDepthMask(GL_FALSE);
    glMatrixMode(GL_MODELVIEW);  glPushMatrix();  glMultMatrixd(M);
    for (int i = 0; i < 4; ++i) {
        const float a = (float)std::min(0.45, 0.45 * G.w[hub[i].motor] / 200.0);
        if (a <= 0.02f) continue;
        const double cx = hub[i].x, cy = hub[i].y, z = hub[i].z + 0.002, R = prop_r;
        const double rr[4] = {0.18 * R, 0.55 * R, 0.80 * R, 1.00 * R};
        const float  aa[4] = {0.0f, 0.55f * a, 0.80f * a, 0.0f};
        for (int k = 0; k < 3; ++k) {
            glBegin(GL_QUAD_STRIP);
            for (int j = 0; j <= 40; ++j) {
                const double t = 2 * 3.14159265358979 * j / 40;
                if (glow) glColor4f(0.15f, 0.85f, 1.00f, aa[k]);  else glColor4f(0.10f, 0.10f, 0.11f, aa[k]);
                glVertex3d(cx + rr[k] * std::cos(t),     cy + rr[k] * std::sin(t),     z);
                if (glow) glColor4f(0.15f, 0.85f, 1.00f, aa[k + 1]);  else glColor4f(0.10f, 0.10f, 0.11f, aa[k + 1]);
                glVertex3d(cx + rr[k + 1] * std::cos(t), cy + rr[k + 1] * std::sin(t), z);
            }
            glEnd();
        }
    }
    glPopMatrix();
    glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
}

inline void draw_x500(const dm::Rig& G, Vec3 pos_ned, Quat q) {
    X500& X = x500();
    const double sc = dm::nearest_spacing(G) / X500::SPACING;
    Hub hub[4];
    for (int i = 0; i < 4; ++i) hub[i] = {G.mx[i] / sc, -G.my[i] / sc, X500::HUB_UP, i};
    draw_mesh(G, pos_ned, q, X.body, X.ccw, X.cw, hub, X500::SPACING, 0.146, false);
}

// The Vision's hubs are fixed in the model; each takes the speed and direction of the rig motor in the same corner (front/back, left/right).
inline void draw_vision(const dm::Rig& G, Vec3 pos_ned, Quat q) {
    Vision& V = vision();
    Hub hub[4];
    int n = 0;
    for (int sx = 1; sx >= -1; sx -= 2) for (int sy = 1; sy >= -1; sy -= 2) {          // sy = +1: the left side of the drone (model y is left)
        int best = 0;  double bd = 1e9;
        for (int i = 0; i < 4; ++i) {                                                  // the rig motor nearest to this corner
            const double dx = G.mx[i] * sx, dy = -G.my[i] * sy;                        // positive when the motor is in the same front/back and left/right half
            const double d = -(dx > 0 ? dx : -1) - (dy > 0 ? dy : -1);
            if (d < bd) { bd = d;  best = i; }
        }
        hub[n++] = {sx * Vision::HX, sy * Vision::HY, Vision::HUB_UP, best};
    }
    draw_mesh(G, pos_ned, q, V.body, V.ccw, V.cw, hub, Vision::SPACING, Vision::R, true);
}

// The detailed Cube quad (drone_hd.h). In the realistic view hd_scene.h lights it; here it uses the simple built-in light.
inline hdm::Frame4 frame_of(const dm::Rig& G) {
    hdm::Frame4 f;
    for (int i = 0; i < 4; ++i) { f.mx[i] = (float)G.mx[i];  f.my[i] = (float)-G.my[i];  f.ccw[i] = G.spin[i] > 0;  f.angle[i] = (float)G.angle[i];  f.speed[i] = (float)std::fabs(G.w[i]); }
    return f;
}
inline void draw_cube(const dm::Rig& G, Vec3 pos_ned, Quat q) {
    const hdm::Frame4 f = frame_of(G);
    GLdouble M[16];  model_matrix(pos_ned, q, 1.0, hdm::leg_depth(f), M);
    const float sun[4] = {0.45f, 1.0f, 0.55f, 0.0f}, amb[4] = {0.45f, 0.45f, 0.5f, 1}, dif[4] = {0.9f, 0.88f, 0.82f, 1};
    glEnable(GL_LIGHTING);  glEnable(GL_LIGHT0);  glEnable(GL_COLOR_MATERIAL);  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);  glEnable(GL_NORMALIZE);
    glLightfv(GL_LIGHT0, GL_POSITION, sun);  glLightfv(GL_LIGHT0, GL_AMBIENT, amb);  glLightfv(GL_LIGHT0, GL_DIFFUSE, dif);
    glPushMatrix();  glMultMatrixd(M);  hdm::solid(f);
    glDisable(GL_LIGHTING);  glDisable(GL_COLOR_MATERIAL);
    hdm::props_blur(f);  glPopMatrix();
}

// The one call the viewers use.
inline void draw_any(int model, int theme, const dm::Rig& G, Vec3 pos_ned, Quat q) {
    if (model == dm::CUBE_HD) { draw_cube(G, pos_ned, q);  return; }
    if (model == dm::X500) {
        if (x500().load()) { draw_x500(G, pos_ned, q);  return; }
        static bool said = false;
        if (!said) { std::fprintf(stderr, "X500 mesh look not available (%s); drawing the camera drone instead\n", x500().error.c_str());  said = true; }
        model = dm::CAMERA;
    }
    if (model == dm::VISION) {
        if (vision().load()) { draw_vision(G, pos_ned, q);  return; }
        static bool said = false;
        if (!said) { std::fprintf(stderr, "PX4 Vision mesh look not available (%s); run tools/get_assets.sh. Drawing the camera drone instead\n", vision().error.c_str());  said = true; }
        model = dm::CAMERA;
    }
    dm::draw_model(model, theme, G, pos_ned, q);
}

}  // namespace dd
