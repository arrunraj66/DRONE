// drone_hd.h: a detailed quadcopter built from simple shapes (piece L1): carbon plates and tube arms, motors with copper windings and bells,
// twisted two-blade propellers, ESCs with heat fins and three phase wires, an orange Cube flight controller on its carrier, GPS mast, battery
// with straps, landing skids, camera gimbal, antennas and lights. Motor positions and spin come from the Rig, so it matches the physics.
// Drawn in the drone's own frame: x forward, y LEFT, z up (metres). Picture only: no physics in here.
#pragma once
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>

namespace hdm {

// The material of the next shapes. The realistic renderer (hd_render.h) fills `prog` and the places of the uniforms; without it this does nothing.
enum Mode { PLAIN = 0, GROUND = 1, CARBON = 2, FACADE = 3, LEAVES = 4, ROAD = 5, WATER = 6 };
struct Slots { int prog = 0, rough = -1, metal = -1, mode = -1, emit = -1;  void (*apply)(float, float, int, float) = nullptr; };
inline Slots& slots() { static Slots s;  return s; }
inline void mat(float r, float g, float b, float rough = 0.6f, float metal = 0.0f, int mode = PLAIN, float emit = 0.0f, float a = 1.0f) {
    glColor4f(r, g, b, a);
    if (slots().prog && slots().apply) slots().apply(rough, metal, mode, emit);
}

struct V { float x, y, z; };
inline V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V operator*(V a, float k) { return {a.x * k, a.y * k, a.z * k}; }
inline V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline V norm(V a) { const float l = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);  return l > 1e-9f ? a * (1.0f / l) : V{0, 0, 1}; }
inline void vx(V p) { glVertex3f(p.x, p.y, p.z); }
inline void nm(V n) { glNormal3f(n.x, n.y, n.z); }
constexpr float TAU = 6.2831853f;

// a round tube from a to b with radii ra and rb, closed at both ends
inline void tube(V a, V b, float ra, float rb, int seg = 20) {
    const V d = norm(b - a), side = norm(cross(d, std::fabs(d.z) > 0.9f ? V{1, 0, 0} : V{0, 0, 1})), up = cross(d, side);
    glBegin(GL_QUAD_STRIP);
    for (int i = 0; i <= seg; ++i) {
        const float t = TAU * i / seg;  const V r = side * std::cos(t) + up * std::sin(t);
        nm(r);  vx(a + r * ra);  vx(b + r * rb);
    }
    glEnd();
    for (int end = 0; end < 2; ++end) {
        const V c = end ? b : a;  const float rad = end ? rb : ra;
        glBegin(GL_TRIANGLE_FAN);  nm(end ? d : d * -1.0f);  vx(c);
        for (int i = 0; i <= seg; ++i) { const float t = TAU * (end ? i : seg - i) / seg;  vx(c + (side * std::cos(t) + up * std::sin(t)) * rad); }
        glEnd();
    }
}

// a box with bevelled vertical edges: centre c, half sizes hx hy hz, bevel b (an 8-sided prism)
inline void slab(V c, float hx, float hy, float hz, float b) {
    const float px[8] = {hx, hx, hx - b, -hx + b, -hx, -hx, -hx + b, hx - b};
    const float py[8] = {-hy + b, hy - b, hy, hy, hy - b, -hy + b, -hy, -hy};
    glBegin(GL_QUADS);
    for (int i = 0; i < 8; ++i) {
        const int j = (i + 1) % 8;
        nm(norm(V{py[j] - py[i], px[i] - px[j], 0}));
        vx({c.x + px[i], c.y + py[i], c.z - hz});  vx({c.x + px[j], c.y + py[j], c.z - hz});
        vx({c.x + px[j], c.y + py[j], c.z + hz});  vx({c.x + px[i], c.y + py[i], c.z + hz});
    }
    glEnd();
    for (int top = 0; top < 2; ++top) {
        glBegin(GL_POLYGON);  glNormal3f(0, 0, top ? 1.0f : -1.0f);
        for (int i = 0; i < 8; ++i) { const int k = top ? i : 7 - i;  vx({c.x + px[k], c.y + py[k], c.z + (top ? hz : -hz)}); }
        glEnd();
    }
}

// a wire that sags: a quadratic curve drawn as short tubes
inline void wire(V a, V mid, V b, float r) {
    V prev = a;
    for (int i = 1; i <= 8; ++i) {
        const float t = i / 8.0f;
        const V p = a * ((1 - t) * (1 - t)) + mid * (2 * t * (1 - t)) + b * (t * t);
        tube(prev, p, r, r, 6);  prev = p;
    }
}

// one propeller: two blades with real twist (steep near the hub, flat at the tip). ccw = turns counter-clockwise seen from above
inline void blades(V hub, float R, float angle, bool ccw, float alpha, int count = 2) {
    const float dir = ccw ? 1.0f : -1.0f;
    for (int k = 0; k < count; ++k) {
        const float a = angle + k * TAU / count;
        const V out{std::cos(a), std::sin(a), 0}, fwd{-std::sin(a) * dir, std::cos(a) * dir, 0};
        const int n = 10;
        glBegin(GL_QUAD_STRIP);
        for (int i = 0; i <= n; ++i) {
            const float s = 0.10f + 0.90f * i / n;                                     // part of the radius
            const float chord = R * 0.20f * std::sin(TAU * 0.5f * (0.12f + 0.86f * s)) + R * 0.015f;
            const float pitch = std::atan(0.62f / (TAU * 0.5f * s + 0.15f));             // a pitch of about 0.6 radius per turn
            const V c = hub + out * (R * s), half = fwd * (0.5f * chord * std::cos(pitch)) + V{0, 0, 0.5f * chord * std::sin(pitch)};
            nm(norm(cross(out * dir, half)));
            const bool tip = s > 0.86f;
            if (tip) glColor4f(1.0f, 0.55f, 0.05f, alpha);  else glColor4f(0.055f, 0.06f, 0.07f, alpha);
            vx(c + half);  vx(c - half);
        }
        glEnd();
    }
}

// What the arms and propellers look like (the LAB tab fills this; the numbers here are the usual look).
struct Look { int arm_shape = 0;  float arm_w = 0.023f, arm_h = 0.023f;  float r = 0.085f, g = 0.09f, b = 0.10f, rough = 0.32f, metal = 0.25f;  bool weave = true;  float prop_r = 0;  int blades = 2; };
inline Look& look() { static Look l;  return l; }

struct Frame4 { float mx[4], my[4];  bool ccw[4];  float angle[4], speed[4]; };    // motor x (forward), y (left), direction, propeller angle, rad/s

inline float nearest(const Frame4& f) {
    float best = 1e9f;
    for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) best = std::min(best, std::hypot(f.mx[i] - f.mx[j], f.my[i] - f.my[j]));
    return best;
}
constexpr float REF_SPACING = 0.354f;                                             // the parts below are sized for a 500 mm-class frame
inline float scale_of(const Frame4& f) { return nearest(f) / REF_SPACING; }
inline float leg_depth(const Frame4& f) { return 0.150f * scale_of(f); }          // how far the feet are below the drone's centre

inline void motor(V at, float k, bool ccw, float angle) {
    mat(0.09f, 0.09f, 0.10f, 0.45f, 0.8f);   tube(at + V{0, 0, 0.000f}, at + V{0, 0, 0.008f * k}, 0.030f * k, 0.030f * k);       // base
    mat(0.55f, 0.57f, 0.60f, 0.40f, 0.9f);   tube(at + V{0, 0, 0.008f * k}, at + V{0, 0, 0.030f * k}, 0.013f * k, 0.013f * k);   // stator iron
    mat(0.86f, 0.45f, 0.16f, 0.35f, 0.9f);                                                                                      // 12 copper windings
    for (int i = 0; i < 12; ++i) {
        const float t = TAU * i / 12;  const V r{std::cos(t), std::sin(t), 0};
        tube(at + r * (0.018f * k) + V{0, 0, 0.010f * k}, at + r * (0.018f * k) + V{0, 0, 0.028f * k}, 0.0042f * k, 0.0042f * k, 8);
    }
    mat(0.08f, 0.08f, 0.09f, 0.30f, 0.85f);                                                                                     // bell: turns with the propeller
    for (int i = 0; i < 9; ++i) {
        const float t = angle + TAU * i / 9;  const V r{std::cos(t), std::sin(t), 0};
        tube(at + r * (0.027f * k) + V{0, 0, 0.010f * k}, at + r * (0.027f * k) + V{0, 0, 0.033f * k}, 0.0052f * k, 0.0052f * k, 8);
    }
    tube(at + V{0, 0, 0.031f * k}, at + V{0, 0, 0.039f * k}, 0.031f * k, 0.027f * k);
    if (ccw) mat(0.95f, 0.45f, 0.05f, 0.3f, 0.7f);  else mat(0.75f, 0.77f, 0.80f, 0.3f, 0.9f);                                 // nut colour tells the direction
    tube(at + V{0, 0, 0.039f * k}, at + V{0, 0, 0.049f * k}, 0.012f * k, 0.012f * k);
    tube(at + V{0, 0, 0.049f * k}, at + V{0, 0, 0.066f * k}, 0.007f * k, 0.003f * k, 10);
}

// the whole drone except the see-through propeller discs (those are drawn last, by props_blur)
inline void solid(const Frame4& f) {
    const Look& lk = look();
    const float k = scale_of(f), R = lk.prop_r > 0 ? std::min(lk.prop_r, nearest(f) * 0.49f) : nearest(f) * 0.40f;
    mat(0.075f, 0.078f, 0.085f, 0.38f, 0.25f, CARBON);
    slab({0, 0, 0.012f * k}, 0.092f * k, 0.072f * k, 0.0020f * k, 0.030f * k);          // top plate
    slab({0, 0, -0.022f * k}, 0.105f * k, 0.078f * k, 0.0020f * k, 0.030f * k);         // bottom plate
    mat(0.95f, 0.45f, 0.05f, 0.35f, 0.8f);                                              // aluminium standoffs
    for (int i = 0; i < 4; ++i) { const float x = (i < 2 ? 0.062f : -0.062f) * k, y = (i % 2 ? 0.048f : -0.048f) * k;  tube({x, y, -0.021f * k}, {x, y, 0.011f * k}, 0.0045f * k, 0.0045f * k, 10); }
    for (int i = 0; i < 4; ++i) {
        const V m{f.mx[i], f.my[i], 0}, d = norm(m), side{-d.y, d.x, 0};
        mat(lk.r, lk.g, lk.b, lk.rough, lk.metal, lk.weave ? CARBON : PLAIN);          // the arm: round, square or a flat plate
        {   const V a0 = d * (0.045f * k) + V{0, 0, -0.006f * k}, a1 = m + V{0, 0, -0.006f * k};
            if (lk.arm_shape == 0) tube(a0, a1, lk.arm_w / 2, lk.arm_w / 2);
            else {
                const V u = side * (lk.arm_w / 2), h{0, 0, lk.arm_h / 2};
                const V c[4] = {u + h, u * -1.0f + h, u * -1.0f - h, u - h}, n[4] = {{0, 0, 1}, side * -1.0f, {0, 0, -1}, side};
                glBegin(GL_QUADS);
                for (int q = 0; q < 4; ++q) { nm(n[q]);  vx(a0 + c[q]);  vx(a1 + c[q]);  vx(a1 + c[(q + 1) % 4]);  vx(a0 + c[(q + 1) % 4]); }
                glEnd();
            } }
        mat(0.95f, 0.45f, 0.05f, 0.35f, 0.8f);            tube(d * (0.082f * k) + V{0, 0, -0.006f * k}, d * (0.100f * k) + V{0, 0, -0.006f * k}, 0.0150f * k, 0.0150f * k);   // clamp
        mat(0.085f, 0.09f, 0.10f, 0.35f, 0.25f, CARBON);  slab(m + V{0, 0, 0.003f * k}, 0.028f * k, 0.028f * k, 0.004f * k, 0.014f * k);   // motor mount
        motor(m + V{0, 0, 0.007f * k}, k, f.ccw[i], f.angle[i]);
        const V e = d * (0.155f * k) + V{0, 0, 0.010f * k};                                  // ESC on the arm: board, heat fins
        mat(0.05f, 0.16f, 0.45f, 0.4f, 0.1f);   tube(e - d * (0.028f * k), e + d * (0.028f * k), 0.0085f * k, 0.0085f * k, 8);
        mat(0.62f, 0.64f, 0.68f, 0.35f, 0.9f);  for (int j = -2; j <= 2; ++j) slab(e + d * (j * 0.010f * k) + V{0, 0, 0.010f * k}, 0.0028f * k, 0.0100f * k, 0.0022f * k, 0.001f * k);
        static const float wc[3][3] = {{0.75f, 0.06f, 0.05f}, {0.90f, 0.75f, 0.05f}, {0.05f, 0.05f, 0.06f}};
        for (int w = 0; w < 3; ++w) {                                                        // three phase wires to the motor
            mat(wc[w][0], wc[w][1], wc[w][2], 0.5f);
            const V off = side * ((w - 1) * 0.0065f * k);
            wire(e + d * (0.028f * k) + off, (e + m) * 0.5f + off + V{0, 0, 0.022f * k}, m - d * (0.026f * k) + off + V{0, 0, 0.010f * k}, 0.0022f * k);
        }
        mat(f.mx[i] > 0 ? 0.1f : 1.0f, f.mx[i] > 0 ? 1.0f : 0.08f, f.mx[i] > 0 ? 0.35f : 0.05f, 0.3f, 0.0f, PLAIN, 0.9f);   // lights: green front, red rear
        slab(m + V{0, 0, -0.022f * k}, 0.010f * k, 0.010f * k, 0.004f * k, 0.003f * k);
        mat(0.085f, 0.09f, 0.10f, 0.35f, 0.3f);
        blades(m + V{0, 0, 0.066f * k}, R, f.angle[i], f.ccw[i], 1.0f, lk.blades);
    }
    // flight controller: black carrier board with white connectors, and the orange cube on it
    mat(0.03f, 0.10f, 0.07f, 0.45f, 0.1f);  slab({0, 0, 0.0175f * k}, 0.050f * k, 0.030f * k, 0.0030f * k, 0.004f * k);
    mat(0.92f, 0.92f, 0.88f, 0.6f);         for (int i = -3; i <= 3; ++i) for (int s = -1; s <= 1; s += 2) slab({i * 0.012f * k, s * 0.027f * k, 0.0235f * k}, 0.0040f * k, 0.0040f * k, 0.0030f * k, 0.001f * k);
    mat(1.00f, 0.42f, 0.02f, 0.30f, 0.35f); slab({0, 0, 0.040f * k}, 0.0195f * k, 0.0195f * k, 0.0190f * k, 0.004f * k);
    mat(0.06f, 0.06f, 0.07f, 0.35f, 0.3f);  slab({0, 0, 0.060f * k}, 0.0150f * k, 0.0150f * k, 0.0012f * k, 0.003f * k);
    mat(0.2f, 0.9f, 1.0f, 0.3f, 0.0f, PLAIN, 1.0f);  slab({0.012f * k, 0, 0.062f * k}, 0.0022f * k, 0.0022f * k, 0.001f * k, 0.0005f * k);
    // GPS and compass on a mast, at the back
    const V foot{-0.070f * k, 0, 0.014f * k}, top{-0.078f * k, 0, 0.130f * k};
    mat(0.07f, 0.07f, 0.08f, 0.3f, 0.6f);    tube(foot, top, 0.0045f * k, 0.0045f * k, 10);
    mat(0.06f, 0.06f, 0.07f, 0.45f, 0.2f);   tube(top, top + V{0, 0, 0.012f * k}, 0.032f * k, 0.033f * k, 28);
    mat(0.90f, 0.91f, 0.93f, 0.35f, 0.1f);   tube(top + V{0, 0, 0.012f * k}, top + V{0, 0, 0.022f * k}, 0.033f * k, 0.022f * k, 28);
    mat(1.00f, 0.42f, 0.02f, 0.4f);          slab(top + V{0.008f * k, 0, 0.023f * k}, 0.012f * k, 0.0030f * k, 0.0008f * k, 0.001f * k);
    // two radio antennas, leaning back and out
    for (int s = -1; s <= 1; s += 2) {
        const V a{-0.090f * k, s * 0.040f * k, 0.010f * k}, b{-0.150f * k, s * 0.078f * k, 0.085f * k};
        mat(0.06f, 0.06f, 0.07f, 0.5f);  tube(a, b, 0.0018f * k, 0.0018f * k, 8);
        mat(0.12f, 0.12f, 0.14f, 0.5f);  tube(b, b + norm(b - a) * (0.030f * k), 0.0042f * k, 0.0042f * k, 10);
    }
    // battery under the bottom plate, two straps, yellow plug
    mat(0.07f, 0.16f, 0.45f, 0.35f, 0.2f);   slab({-0.008f * k, 0, -0.048f * k}, 0.078f * k, 0.028f * k, 0.022f * k, 0.008f * k);
    mat(0.04f, 0.04f, 0.045f, 0.9f);         for (int s = -1; s <= 1; s += 2) slab({s * 0.040f * k - 0.008f * k, 0, -0.047f * k}, 0.008f * k, 0.0295f * k, 0.0245f * k, 0.004f * k);
    mat(0.98f, 0.76f, 0.02f, 0.4f);          slab({-0.095f * k, 0, -0.048f * k}, 0.008f * k, 0.010f * k, 0.007f * k, 0.002f * k);
    mat(0.75f, 0.06f, 0.05f, 0.5f);          wire({-0.086f * k, 0.006f * k, -0.046f * k}, {-0.125f * k, 0.01f * k, -0.020f * k}, {-0.085f * k, 0.008f * k, -0.020f * k}, 0.0038f * k);
    mat(0.05f, 0.05f, 0.06f, 0.5f);          wire({-0.086f * k, -0.006f * k, -0.046f * k}, {-0.128f * k, -0.01f * k, -0.022f * k}, {-0.085f * k, -0.008f * k, -0.020f * k}, 0.0038f * k);
    // camera on a small gimbal at the front
    mat(0.55f, 0.57f, 0.60f, 0.35f, 0.9f);   tube({0.095f * k, 0, -0.024f * k}, {0.112f * k, 0, -0.045f * k}, 0.004f * k, 0.004f * k, 10);
    mat(0.07f, 0.07f, 0.08f, 0.35f, 0.4f);   slab({0.118f * k, 0, -0.056f * k}, 0.020f * k, 0.026f * k, 0.018f * k, 0.007f * k);
    mat(0.55f, 0.57f, 0.60f, 0.25f, 0.95f);  tube({0.137f * k, 0, -0.056f * k}, {0.146f * k, 0, -0.056f * k}, 0.0140f * k, 0.0140f * k);
    mat(0.02f, 0.05f, 0.12f, 0.04f, 0.9f);   tube({0.146f * k, 0, -0.056f * k}, {0.149f * k, 0, -0.056f * k}, 0.0105f * k, 0.0060f * k);
    // landing gear: two skids
    for (int s = -1; s <= 1; s += 2) {
        const float y = s * 0.115f * k, z = -0.142f * k;
        mat(0.085f, 0.09f, 0.10f, 0.35f, 0.3f, CARBON);
        for (int x = -1; x <= 1; x += 2) tube({x * 0.050f * k, s * 0.055f * k, -0.022f * k}, {x * 0.072f * k, y, z}, 0.0065f * k, 0.0065f * k, 10);
        tube({-0.125f * k, y, z}, {0.125f * k, y, z}, 0.0070f * k, 0.0070f * k, 12);
        mat(0.95f, 0.45f, 0.05f, 0.7f);
        for (int x = -1; x <= 1; x += 2) tube({x * 0.108f * k, y, z}, {x * 0.130f * k, y, z}, 0.0090f * k, 0.0090f * k, 12);
    }
}

// spinning propellers look like faint discs; draw them after everything solid
inline void props_blur(const Frame4& f) {
    const float k = scale_of(f), R = look().prop_r > 0 ? std::min(look().prop_r, nearest(f) * 0.49f) : nearest(f) * 0.40f;
    glEnable(GL_BLEND);  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);  glDepthMask(GL_FALSE);
    for (int i = 0; i < 4; ++i) {
        const float a = std::min(1.0f, f.speed[i] / 300.0f);
        if (a <= 0.02f) continue;
        const V c{f.mx[i], f.my[i], 0.074f * k};
        mat(0.55f, 0.60f, 0.68f, 0.3f, 0.0f, PLAIN, 0.0f, 0.13f * a);
        glBegin(GL_TRIANGLE_FAN);  glNormal3f(0, 0, 1);  vx(c);
        for (int j = 0; j <= 40; ++j) { const float t = TAU * j / 40;  vx(c + V{std::cos(t), std::sin(t), 0} * R); }
        glEnd();
        mat(1.0f, 0.55f, 0.05f, 0.3f, 0.0f, PLAIN, 0.0f, 0.22f * a);
        glBegin(GL_QUAD_STRIP);  glNormal3f(0, 0, 1);
        for (int j = 0; j <= 40; ++j) { const float t = TAU * j / 40;  const V r{std::cos(t), std::sin(t), 0};  vx(c + r * (R * 0.91f));  vx(c + r * R); }
        glEnd();
    }
    glDepthMask(GL_TRUE);  glDisable(GL_BLEND);
}

}  // namespace hdm
