// hd_render.h: the realistic renderer (piece L1). One small program on the graphics card ("shader") lights every pixel: sun with real shadows,
// light from the sky and bounced from the ground, shine, haze, and film-like tone. A second one draws the sky with clouds.
// Shadows: the scene is first drawn as the sun sees it into two depth pictures (a sharp one around the drone, a wide one for the town).
#pragma once
#ifndef GL_GLEXT_PROTOTYPES
#define GL_GLEXT_PROTOTYPES 1
#endif
#include <GLFW/glfw3.h>
#include <GL/glext.h>
#include <cmath>
#include <cstdio>
#include <string>
#include "drone_hd.h"

namespace hdm {
inline void set_uniforms(float rough, float metal, int mode, float emit) {
    const Slots& s = slots();
    glUniform1f(s.rough, rough);  glUniform1f(s.metal, metal);  glUniform1i(s.mode, mode);  glUniform1f(s.emit, emit);
}
}  // namespace hdm

namespace hd {

struct Light { float sun_dir[3], sun_col[3], sky_col[3], ground_col[3], horizon[3], zenith[3];  float fog = 0, daylight = 1; };
struct View { float cx, cy, cz, yaw, pitch;  int w, h;  float fov_deg = 60;  int x = 0, y = 0;  bool reuse_shadows = false; };

inline const char* VS = R"(
#version 120
uniform mat4 uViewInv;
varying vec3 vW, vN, vObj;  varying vec4 vC;
void main() {
    vec4 eye = gl_ModelViewMatrix * gl_Vertex;
    vW = (uViewInv * eye).xyz;
    vN = mat3(uViewInv[0].xyz, uViewInv[1].xyz, uViewInv[2].xyz) * (gl_NormalMatrix * gl_Normal);
    vObj = gl_Vertex.xyz;  vC = gl_Color;
    gl_Position = gl_ProjectionMatrix * eye;
}
)";

inline const char* FS = R"(
#version 120
uniform vec3 uEye, uSun, uSunCol, uSkyCol, uGndCol, uHorizon;
uniform float uFog, uTime, uRough, uMetal, uEmit, uNight;
uniform int uMode;
uniform sampler2D uShadowNear, uShadowFar;
uniform mat4 uNear, uFar;
varying vec3 vW, vN, vObj;  varying vec4 vC;

float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
float noise(vec2 p) { vec2 i = floor(p), f = fract(p);  f = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1, 0)), f.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), f.x), f.y); }
float fbm(vec2 p) { float s = 0.0, a = 0.5;  for (int i = 0; i < 4; ++i) { s += a * noise(p);  p *= 2.13;  a *= 0.5; }  return s; }

float shadow_in(sampler2D map, mat4 m, float texel, float bias) {
    vec4 q = m * vec4(vW, 1.0);  vec3 p = q.xyz / q.w * 0.5 + 0.5;
    if (p.x < 0.002 || p.x > 0.998 || p.y < 0.002 || p.y > 0.998 || p.z > 1.0) return -1.0;
    float lit = 0.0;
    for (int x = -1; x <= 1; ++x) for (int y = -1; y <= 1; ++y)
        lit += (p.z - bias <= texture2D(map, p.xy + vec2(x, y) * texel).r) ? 1.0 : 0.0;
    return lit / 9.0;
}

void main() {
    vec3 n = normalize(vN), V = normalize(uEye - vW);
    if (dot(n, V) < 0.0) n = -n;
    vec3 base = vC.rgb;  float rough = uRough, metal = uMetal, emit = uEmit;
    float dist = length(uEye - vW);
    if (uMode == 1) {                                           // ground: grass with patches, dry spots and soil, and a faint 5 m grid
        vec2 p = vW.xz;
        float big = fbm(p * 0.045), mid = fbm(p * 0.55 + 7.0), fine = noise(p * 9.0), blade = noise(p * 47.0);
        base = mix(vec3(0.19, 0.27, 0.11), vec3(0.30, 0.37, 0.17), mid);
        base = mix(base, vec3(0.42, 0.37, 0.19), smoothstep(0.52, 0.72, big) * 0.75);
        base = mix(base, vec3(0.30, 0.23, 0.15), smoothstep(0.66, 0.80, fbm(p * 0.17 + 31.0)) * 0.8);
        float near = 1.0 - smoothstep(6.0, 26.0, dist);
        base *= 1.0 + near * ((fine - 0.5) * 0.28 + (blade - 0.5) * 0.22);
        vec2 g = abs(fract(p / 5.0 - 0.5) - 0.5) * 5.0;
        float line = 1.0 - smoothstep(0.0, max(0.03, dist * 0.0022), min(g.x, g.y));
        base = mix(base, vec3(0.75, 0.80, 0.70), line * 0.16);
        rough = 0.95;
    } else if (uMode == 2) {                                    // carbon fibre twill, 2.5 mm threads; fades out with distance
        vec2 uv = (abs(vN.y) > abs(vN.x) ? vObj.xy : vObj.yz + vObj.xx) / 0.0025;
        float t = mod(floor(uv.x) + floor(uv.y * 0.5), 2.0);
        float thread = 0.5 + 0.5 * sin(6.2831 * (t > 0.5 ? uv.x : uv.y));
        float fade = 1.0 - smoothstep(0.8, 2.6, dist);
        base *= 1.0 + fade * (t * 0.9 + thread * 0.35 - 0.45);
        rough = mix(rough, 0.22 + 0.3 * t, fade);
    } else if (uMode == 3 && abs(n.y) < 0.5) {                  // a wall: rows of windows every 3 m
        vec2 uv = vec2(dot(vW.xz, vec2(-n.z, n.x)) / 2.4, vW.y / 3.0);
        vec2 f = fract(uv);  float id = hash(floor(uv) + floor(n.xz * 7.0));
        float win = step(0.18, f.x) * step(f.x, 0.82) * step(0.30, f.y) * step(f.y, 0.82);
        float frame = win * (1.0 - step(0.22, f.x) * step(f.x, 0.78) * step(0.34, f.y) * step(f.y, 0.78) * step(0.015, abs(f.x - 0.5)));
        base *= 0.92 + 0.16 * noise(vW.xy * 3.0 + vW.zz * 3.0);
        base *= 1.0 - 0.28 * step(f.y, 0.06);                   // a shadow line at every floor
        if (win > 0.5) {
            base = mix(vec3(0.05, 0.08, 0.12), vec3(0.14, 0.18, 0.22), id);  rough = 0.06;  metal = 0.65;
            if (uNight > 0.5 && id < 0.42) { base = vec3(1.0, 0.78, 0.42);  emit = 0.9;  metal = 0.0; }
        }
        if (frame > 0.5) { base = vec3(0.55, 0.56, 0.58);  rough = 0.4;  metal = 0.6;  emit = 0.0; }
    } else if (uMode == 4) {                                    // leaves
        float l = noise(vW.xz * 11.0 + vW.y * 7.0), l2 = noise(vW.xy * 23.0 + vW.z * 17.0);
        base *= 0.55 + 0.65 * l + 0.35 * l2;
        n = normalize(n + 0.7 * vec3(l - 0.5, l2 - 0.5, noise(vW.zy * 19.0) - 0.5));
        rough = 0.9;
    } else if (uMode == 5) {                                    // asphalt and concrete
        base *= 0.82 + 0.36 * noise(vW.xz * 14.0) * (1.0 - smoothstep(10.0, 40.0, dist)) + 0.14 * fbm(vW.xz * 0.6);
        rough = 0.85;
    } else if (uMode == 6) {                                    // water: moving ripples
        float a = noise(vW.xz * 1.7 + vec2(uTime * 0.6, uTime * 0.25)), b = noise(vW.xz * 2.9 - vec2(uTime * 0.3, uTime * 0.7));
        n = normalize(vec3((a - 0.5) * 0.35, 1.0, (b - 0.5) * 0.35));  rough = 0.08;  metal = 0.55;
    }
    vec3 alb = pow(max(base, 0.0), vec3(2.2));
    float ndl = max(dot(n, uSun), 0.0);
    float sh = 1.0;
    if (ndl > 0.0) {
        float bias = 0.0006 + 0.0016 * (1.0 - ndl);
        float s = shadow_in(uShadowNear, uNear, 1.0 / 2048.0, bias * 0.6);
        if (s < 0.0) s = shadow_in(uShadowFar, uFar, 1.0 / 2048.0, bias);
        if (s >= 0.0) sh = s;
    }
    vec3 amb = mix(uGndCol, uSkyCol, n.y * 0.5 + 0.5);
    vec3 H = normalize(uSun + V);
    float shin = 2.0 / max(rough * rough * rough * rough, 0.0008) - 2.0;
    float D = pow(max(dot(n, H), 0.0), shin) * (shin + 2.0) / 8.0;
    vec3 F0 = mix(vec3(0.04), alb, metal);
    vec3 F = F0 + (1.0 - F0) * pow(1.0 - max(dot(V, H), 0.0), 5.0);
    vec3 col = alb * (1.0 - metal) * (uSunCol * ndl * sh + amb) + min(F * D, vec3(6.0)) * uSunCol * ndl * sh;
    vec3 R = reflect(-V, n);                                    // shiny things mirror the sky and the ground
    vec3 env = mix(uGndCol * 1.3, mix(uHorizon * uHorizon, uSkyCol * 1.6, clamp(R.y, 0.0, 1.0)), smoothstep(-0.15, 0.15, R.y));
    col += env * F0 * (1.0 - rough) + alb * metal * amb * 0.35;
    col += alb * emit * 2.2;
    col = (col * (2.51 * col + 0.03)) / (col * (2.43 * col + 0.59) + 0.14);      // film-like tone
    col = pow(clamp(col, 0.0, 1.0), vec3(1.0 / 2.2));
    float haze = 1.0 - exp(-pow(dist * (0.0008 + uFog * 0.03), 2.0));
    gl_FragColor = vec4(mix(col, uHorizon, haze), vC.a);
}
)";

inline const char* SKY_VS = R"(
#version 120
varying vec2 vP;
void main() { vP = gl_Vertex.xy;  gl_Position = vec4(gl_Vertex.xy, 0.0, 1.0); }
)";
inline const char* SKY_FS = R"(
#version 120
uniform mat4 uViewInv;  uniform vec2 uTan;
uniform vec3 uSun, uHorizon, uZenith;  uniform float uTime, uDay, uFog;
varying vec2 vP;
float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
float noise(vec2 p) { vec2 i = floor(p), f = fract(p);  f = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1, 0)), f.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), f.x), f.y); }
void main() {
    vec3 d = normalize(mat3(uViewInv[0].xyz, uViewInv[1].xyz, uViewInv[2].xyz) * vec3(vP * uTan, -1.0));
    float up = max(d.y, 0.0);
    vec3 col = mix(uHorizon, uZenith, pow(up, 0.55));
    float s = max(dot(d, uSun), 0.0);
    col += vec3(1.0, 0.85, 0.6) * (pow(s, 900.0) * 1.4 + pow(s, 14.0) * 0.22) * uDay;
    if (d.y > 0.02) {
        vec2 p = d.xz / (d.y + 0.12) * 1.6 + vec2(uTime * 0.006, uTime * 0.002);
        float c = 0.0, a = 0.5;
        for (int i = 0; i < 5; ++i) { c += a * noise(p);  p = p * 2.07 + 5.3;  a *= 0.5; }
        float cover = smoothstep(0.50 - uFog * 0.25, 0.80, c) * smoothstep(0.02, 0.22, d.y);
        col = mix(col, mix(uHorizon, vec3(1.0, 0.98, 0.95), 0.75 * uDay + 0.05), cover * 0.85);
    }
    col = mix(col, uHorizon, clamp(uFog * 0.8, 0.0, 1.0));
    gl_FragColor = vec4(col, 1.0);
}
)";

struct Renderer {
    static constexpr int SIZE = 2048;
    GLuint prog = 0, sky_prog = 0, fbo[2] = {0, 0}, tex[2] = {0, 0};
    float lp[2][16], lv[2][16], vinv[16];
    bool tried = false, ready = false;
    std::string error;

    static GLuint compile(const char* vs, const char* fs, std::string& err) {
        GLuint p = glCreateProgram();
        const char* src[2] = {vs, fs};  const GLenum kind[2] = {GL_VERTEX_SHADER, GL_FRAGMENT_SHADER};
        for (int i = 0; i < 2; ++i) {
            GLuint s = glCreateShader(kind[i]);
            glShaderSource(s, 1, &src[i], nullptr);  glCompileShader(s);
            GLint ok = 0;  glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
            if (!ok) { char log[2000] = {0};  glGetShaderInfoLog(s, sizeof log, nullptr, log);  err = log;  return 0; }
            glAttachShader(p, s);  glDeleteShader(s);
        }
        glLinkProgram(p);
        GLint ok = 0;  glGetProgramiv(p, GL_LINK_STATUS, &ok);
        if (!ok) { char log[2000] = {0};  glGetProgramInfoLog(p, sizeof log, nullptr, log);  err = log;  return 0; }
        return p;
    }

    bool init() {                                    // once; on failure the old daylight style stays in use
        if (tried) return ready;
        tried = true;
        prog = compile(VS, FS, error);  sky_prog = prog ? compile(SKY_VS, SKY_FS, error) : 0;
        if (!prog || !sky_prog) { std::fprintf(stderr, "realistic view not available: %s\n", error.c_str());  return false; }
        glGenFramebuffers(2, fbo);  glGenTextures(2, tex);
        for (int i = 0; i < 2; ++i) {
            glBindTexture(GL_TEXTURE_2D, tex[i]);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, SIZE, SIZE, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glBindFramebuffer(GL_FRAMEBUFFER, fbo[i]);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, tex[i], 0);
            glDrawBuffer(GL_NONE);  glReadBuffer(GL_NONE);
            if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) { error = "shadow buffer not complete";  std::fprintf(stderr, "realistic view not available: %s\n", error.c_str());  glBindFramebuffer(GL_FRAMEBUFFER, 0);  return false; }
        }
        glBindFramebuffer(GL_FRAMEBUFFER, 0);  glDrawBuffer(GL_BACK);  glReadBuffer(GL_BACK);
        glBindTexture(GL_TEXTURE_2D, 0);
        ready = true;  return true;
    }

    // draw `casters` as the sun sees them: an area of +-radius metres round (x, y, z)
    template <class F> void shadow_pass(int i, const Light& L, float x, float y, float z, float radius, F casters) {
        glBindFramebuffer(GL_FRAMEBUFFER, fbo[i]);
        glViewport(0, 0, SIZE, SIZE);  glClear(GL_DEPTH_BUFFER_BIT);
        const float dist = 120.0f;
        glMatrixMode(GL_PROJECTION);  glPushMatrix();  glLoadIdentity();  glOrtho(-radius, radius, -radius, radius, 1.0, 2 * dist);
        glGetFloatv(GL_PROJECTION_MATRIX, lp[i]);
        glMatrixMode(GL_MODELVIEW);  glPushMatrix();  glLoadIdentity();
        const float az = std::atan2(L.sun_dir[0], L.sun_dir[2]) * 57.29578f, el = std::asin(L.sun_dir[1]) * 57.29578f;
        glTranslatef(0, 0, -dist);  glRotatef(el, 1, 0, 0);  glRotatef(-az, 0, 1, 0);  glTranslatef(-x, -y, -z);
        glGetFloatv(GL_MODELVIEW_MATRIX, lv[i]);
        glEnable(GL_DEPTH_TEST);  glDisable(GL_BLEND);  glDisable(GL_LIGHTING);
        glEnable(GL_POLYGON_OFFSET_FILL);  glPolygonOffset(1.5f, 2.0f);
        casters();
        glDisable(GL_POLYGON_OFFSET_FILL);
        glPopMatrix();  glMatrixMode(GL_PROJECTION);  glPopMatrix();  glMatrixMode(GL_MODELVIEW);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    void find_view_inverse(const View& v) {          // the opposite of the camera matrix the viewer sets
        glMatrixMode(GL_MODELVIEW);  glPushMatrix();  glLoadIdentity();
        glTranslatef(v.cx, v.cy, v.cz);  glRotatef(v.yaw, 0, 1, 0);  glRotatef(v.pitch, 1, 0, 0);
        glGetFloatv(GL_MODELVIEW_MATRIX, vinv);
        glPopMatrix();
    }

    void sky(const View& v, const Light& L, float t) {
        const float ty = std::tan(v.fov_deg * 3.14159265f / 360.0f), tx = ty * (float)v.w / (float)v.h;
        glUseProgram(sky_prog);
        glUniformMatrix4fv(glGetUniformLocation(sky_prog, "uViewInv"), 1, GL_FALSE, vinv);
        glUniform2f(glGetUniformLocation(sky_prog, "uTan"), tx, ty);
        glUniform3fv(glGetUniformLocation(sky_prog, "uSun"), 1, L.sun_dir);
        glUniform3fv(glGetUniformLocation(sky_prog, "uHorizon"), 1, L.horizon);
        glUniform3fv(glGetUniformLocation(sky_prog, "uZenith"), 1, L.zenith);
        glUniform1f(glGetUniformLocation(sky_prog, "uTime"), t);
        glUniform1f(glGetUniformLocation(sky_prog, "uDay"), L.daylight);
        glUniform1f(glGetUniformLocation(sky_prog, "uFog"), L.fog);
        glDisable(GL_DEPTH_TEST);  glDepthMask(GL_FALSE);
        glBegin(GL_QUADS);  glVertex2f(-1, -1);  glVertex2f(1, -1);  glVertex2f(1, 1);  glVertex2f(-1, 1);  glEnd();
        glDepthMask(GL_TRUE);  glEnable(GL_DEPTH_TEST);
        glUseProgram(0);
    }

    void begin(const View& v, const Light& L, float t) {
        glUseProgram(prog);
        auto at = [&](const char* n) { return glGetUniformLocation(prog, n); };
        glUniformMatrix4fv(at("uViewInv"), 1, GL_FALSE, vinv);
        glUniform3f(at("uEye"), v.cx, v.cy, v.cz);
        glUniform3fv(at("uSun"), 1, L.sun_dir);  glUniform3fv(at("uSunCol"), 1, L.sun_col);
        glUniform3fv(at("uSkyCol"), 1, L.sky_col);  glUniform3fv(at("uGndCol"), 1, L.ground_col);  glUniform3fv(at("uHorizon"), 1, L.horizon);
        glUniform1f(at("uFog"), L.fog);  glUniform1f(at("uTime"), t);  glUniform1f(at("uNight"), L.daylight < 0.35f ? 1.0f : 0.0f);
        const char* names[2][2] = {{"uNear", "uShadowNear"}, {"uFar", "uShadowFar"}};
        for (int i = 0; i < 2; ++i) {
            float m[16];                               // m = projection * view of the sun
            for (int c = 0; c < 4; ++c) for (int r = 0; r < 4; ++r) { m[c * 4 + r] = 0;  for (int k = 0; k < 4; ++k) m[c * 4 + r] += lp[i][k * 4 + r] * lv[i][c * 4 + k]; }
            glUniformMatrix4fv(at(names[i][0]), 1, GL_FALSE, m);
            glActiveTexture(GL_TEXTURE1 + i);  glBindTexture(GL_TEXTURE_2D, tex[i]);
            glUniform1i(at(names[i][1]), 1 + i);
        }
        glActiveTexture(GL_TEXTURE0);
        hdm::Slots& s = hdm::slots();
        s.prog = (int)prog;  s.rough = at("uRough");  s.metal = at("uMetal");  s.mode = at("uMode");  s.emit = at("uEmit");  s.apply = hdm::set_uniforms;
    }
    void end() {
        hdm::slots().prog = 0;
        for (int i = 0; i < 2; ++i) { glActiveTexture(GL_TEXTURE1 + i);  glBindTexture(GL_TEXTURE_2D, 0); }
        glActiveTexture(GL_TEXTURE0);  glUseProgram(0);
    }
};
inline Renderer& renderer() { static Renderer r;  return r; }

}  // namespace hd
