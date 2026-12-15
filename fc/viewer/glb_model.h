// glb_model.h - load a .glb 3D model (glTF 2.0 binary) and draw it with our own lighting shader.
// Everyday picture: a .glb file is a parcel holding the shapes (triangles) and a paint label per shape
// (colour, how metallic, how rough). This file opens the parcel, puts the shapes on the graphics card,
// and draws them with a small program (a "shader") that works out the light on every pixel.
// Loader: cgltf (MIT, third_party/cgltf). Shader: GLSL 1.20, runs on any OpenGL with shaders (2.0 and up).
#pragma once
#ifndef GL_GLEXT_PROTOTYPES
#define GL_GLEXT_PROTOTYPES 1   // (the build also sets it for the whole program, because some OpenGL headers read glext.h early)
#endif
#include <GLFW/glfw3.h>
#include <GL/glext.h>      // the shader and buffer functions (GL 2.0 and up); the system's libGL provides them
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#define CGLTF_IMPLEMENTATION
#include "cgltf.h"

namespace glb {

struct Prim {
    std::string name;
    float base[3] = {0.5f, 0.5f, 0.5f};  float metal = 0, rough = 0.6f, clear = 0;  bool weave = false;
    std::vector<float> data;                // x y z nx ny nz, per vertex
    std::vector<unsigned> idx;
    GLuint vbo = 0, ibo = 0;
};
struct Model {
    std::vector<Prim> prims;
    float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};     // bounding box in the model's own frame
    size_t triangles() const { size_t n = 0; for (auto& p : prims) n += p.idx.size() / 3; return n; }
};

// ---- read a .glb file into memory (no graphics card needed) ----
inline bool load(const std::string& path, Model& out, std::string& err) {
    cgltf_options opt{};  cgltf_data* d = nullptr;
    if (cgltf_parse_file(&opt, path.c_str(), &d) != cgltf_result_success) { err = "cannot read " + path;  return false; }
    if (cgltf_load_buffers(&opt, d, path.c_str()) != cgltf_result_success) { err = "cannot load buffers of " + path;  cgltf_free(d);  return false; }
    for (cgltf_size ni = 0; ni < d->nodes_count; ++ni) {
        const cgltf_node& nd = d->nodes[ni];
        if (!nd.mesh) continue;
        float W[16];  cgltf_node_transform_world(&nd, W);                      // column-major, the node's place in the model
        for (cgltf_size pi = 0; pi < nd.mesh->primitives_count; ++pi) {
            const cgltf_primitive& pr = nd.mesh->primitives[pi];
            if (pr.type != cgltf_primitive_type_triangles) continue;
            const cgltf_accessor *ap = nullptr, *an = nullptr;
            for (cgltf_size a = 0; a < pr.attributes_count; ++a) {
                if (pr.attributes[a].type == cgltf_attribute_type_position) ap = pr.attributes[a].data;
                if (pr.attributes[a].type == cgltf_attribute_type_normal) an = pr.attributes[a].data;
            }
            if (!ap || !an || !pr.indices) { err = "primitive without positions, normals or indices in " + path;  cgltf_free(d);  return false; }
            Prim P;  P.name = nd.name ? nd.name : (nd.mesh->name ? nd.mesh->name : "part");
            if (pr.material && pr.material->has_pbr_metallic_roughness) {
                const auto& m = pr.material->pbr_metallic_roughness;
                for (int k = 0; k < 3; ++k) P.base[k] = m.base_color_factor[k];
                P.metal = m.metallic_factor;  P.rough = m.roughness_factor;
            }
            P.weave = P.name.find("Carbon") != std::string::npos;
            P.clear = P.weave ? 1.0f : (P.name == "Prop" ? 0.7f : 0.0f);          // glossy lacquer layer on carbon and on the propeller
            const cgltf_size nv = ap->count;  std::vector<float> pos(nv * 3), nor(nv * 3);
            cgltf_accessor_unpack_floats(ap, pos.data(), nv * 3);  cgltf_accessor_unpack_floats(an, nor.data(), nv * 3);
            P.data.resize(nv * 6);
            for (cgltf_size v = 0; v < nv; ++v) {
                const float *p = &pos[v * 3], *n = &nor[v * 3];
                float x = W[0] * p[0] + W[4] * p[1] + W[8] * p[2] + W[12], y = W[1] * p[0] + W[5] * p[1] + W[9] * p[2] + W[13], z = W[2] * p[0] + W[6] * p[1] + W[10] * p[2] + W[14];
                float nx = W[0] * n[0] + W[4] * n[1] + W[8] * n[2], ny = W[1] * n[0] + W[5] * n[1] + W[9] * n[2], nz = W[2] * n[0] + W[6] * n[1] + W[10] * n[2];
                const float nl = std::sqrt(nx * nx + ny * ny + nz * nz);  if (nl > 0) { nx /= nl;  ny /= nl;  nz /= nl; }
                float* o = &P.data[v * 6];  o[0] = x;  o[1] = y;  o[2] = z;  o[3] = nx;  o[4] = ny;  o[5] = nz;
                const float c[3] = {x, y, z};
                for (int k = 0; k < 3; ++k) { if (c[k] < out.lo[k]) out.lo[k] = c[k];  if (c[k] > out.hi[k]) out.hi[k] = c[k]; }
            }
            P.idx.resize(pr.indices->count);
            for (cgltf_size i = 0; i < pr.indices->count; ++i) P.idx[i] = (unsigned)cgltf_accessor_read_index(pr.indices, i);
            out.prims.push_back(std::move(P));
        }
    }
    cgltf_free(d);
    if (out.prims.empty()) { err = "no triangles found in " + path;  return false; }
    return true;
}

// ---- put the shapes on the graphics card ----
inline void upload(Model& m) {
    for (auto& p : m.prims) {
        glGenBuffers(1, &p.vbo);  glBindBuffer(GL_ARRAY_BUFFER, p.vbo);  glBufferData(GL_ARRAY_BUFFER, p.data.size() * sizeof(float), p.data.data(), GL_STATIC_DRAW);
        glGenBuffers(1, &p.ibo);  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, p.ibo);  glBufferData(GL_ELEMENT_ARRAY_BUFFER, p.idx.size() * sizeof(unsigned), p.idx.data(), GL_STATIC_DRAW);
    }
    glBindBuffer(GL_ARRAY_BUFFER, 0);  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
}

// ---- the lighting program ("shader") ----
// Vertex part: moves each corner to the screen and hands the normal and position to the pixel part.
// Pixel part: for every pixel it adds (1) the sun as a matte glow and a shiny highlight (GGX, the usual "physically based" shine),
//   (2) sky light from above and ground light from below, (3) a faint mirror of the sky on shiny parts (Fresnel: surfaces shine more at a shallow angle),
//   then squeezes the brightness into the screen range (tone map) and applies the screen's gamma.
// Carbon parts get a fine woven pattern: it changes the shine from tile to tile, like real carbon cloth.
static const char* VERT = R"(#version 120
varying vec3 vN; varying vec3 vP; varying vec3 vO;
void main() {
    vN = normalize(gl_NormalMatrix * gl_Normal);
    vec4 e = gl_ModelViewMatrix * gl_Vertex;
    vP = e.xyz;  vO = gl_Vertex.xyz;
    gl_Position = gl_ProjectionMatrix * e;
})";
static const char* FRAG = R"(#version 120
varying vec3 vN; varying vec3 vP; varying vec3 vO;
uniform vec3 u_base; uniform float u_metal; uniform float u_rough; uniform float u_weave; uniform float u_clear;
uniform vec3 u_light; uniform vec3 u_up; uniform vec3 u_sun; uniform vec3 u_sky; uniform vec3 u_gnd; uniform float u_alpha;
const float PI = 3.14159265;
vec3 aces(vec3 x) { return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0); }
float ggx(float NH, float a2) { float d = NH * NH * (a2 - 1.0) + 1.0;  return a2 / (PI * d * d); }
// What a mirror would see in direction R: blue sky overhead, bright haze at the horizon, dark ground below, and the sun as a bright spot.
// A rough surface sees a blurred version, so blur grows with roughness r.
vec3 environment(vec3 R, vec3 L, float r) {
    float h = dot(R, u_up);
    vec3 horizon = vec3(0.80, 0.88, 0.96) * 1.15;
    vec3 sky = mix(horizon, u_sky * 1.1, pow(clamp(h, 0.0, 1.0), 0.5));
    vec3 gnd = mix(horizon * 0.30, u_gnd, clamp(-h * 3.0, 0.0, 1.0));
    vec3 e = mix(gnd, sky, smoothstep(-0.08, 0.08, h));
    float sd = max(dot(R, L), 0.0);
    e += u_sun * (pow(sd, mix(900.0, 8.0, r)) * mix(18.0, 0.3, r));            // the sun's reflection: tiny and fierce when smooth, wide and weak when rough
    return mix(e, vec3(0.45, 0.55, 0.70), r * r * 0.55);                        // a rough surface averages the whole sky
}
void main() {
    vec3 N = normalize(vN);
    vec3 V = normalize(-vP);
    if (dot(N, V) < 0.0) N = -N;                                   // show the inside faces correctly too
    vec3 base = pow(u_base, vec3(2.2));                             // colours in the file are screen colours; light maths wants linear
    float rough = u_rough, shade = 1.0;
    if (u_weave > 0.5) {                                            // carbon cloth: a twill of small tiles
        vec2 g = vO.xy * 600.0;
        float a = sin(g.x + g.y) * sin(g.x - g.y);
        float tile = step(0.0, sin(floor(g.x / 3.14159) * 3.14159 + floor(g.y / 3.14159) * 1.7));
        rough = clamp(rough + 0.12 * a * tile, 0.05, 1.0);
        shade = 1.0 + 0.35 * a * (tile - 0.5);
    }
    base *= shade;
    float r = clamp(rough, 0.04, 1.0), a2 = r * r * r * r;
    vec3 L = normalize(u_light), H = normalize(L + V);
    float NL = max(dot(N, L), 0.0), NV = max(dot(N, V), 1e-3), NH = max(dot(N, H), 0.0), VH = max(dot(V, H), 0.0);
    vec3 F0 = mix(vec3(0.04), base, u_metal);
    vec3 F = F0 + (1.0 - F0) * pow(1.0 - VH, 5.0);
    float k = (r + 1.0) * (r + 1.0) / 8.0;
    float G = (NL / (NL * (1.0 - k) + k)) * (NV / (NV * (1.0 - k) + k));                       // self-shadowing of tiny bumps
    vec3 spec = ggx(NH, a2) * G * F / max(4.0 * NL * NV, 1e-3);
    vec3 diff = (1.0 - F) * (1.0 - u_metal) * base / PI;
    vec3 col = (diff + spec) * u_sun * NL;                                                     // 1. the sun
    // 2. soft light from the sky above and the ground below
    float up = dot(N, u_up) * 0.5 + 0.5;
    vec3 amb = mix(u_gnd, u_sky, up);
    col += amb * base * (1.0 - u_metal);
    // 3. a weak fill light from the side opposite the sun, so the shadow side is not dead black
    vec3 Lf = normalize(-L + 0.5 * u_up);
    col += max(dot(N, Lf), 0.0) * vec3(0.55, 0.65, 0.85) * 0.35 * base * (1.0 - u_metal);
    // 4. reflection of the surroundings (stronger at a shallow angle: Fresnel)
    vec3 R = reflect(-V, N);
    vec3 Fr = F0 + (max(vec3(1.0 - r), F0) - F0) * pow(1.0 - NV, 5.0);
    col += environment(R, L, r) * Fr;
    // 5. glossy lacquer on top (carbon, propeller): a second, smoother shiny layer that mirrors sky and sun
    if (u_clear > 0.0) {
        float Fc = 0.04 + 0.96 * pow(1.0 - NV, 5.0);
        float rc = 0.10;
        col *= 1.0 - 0.5 * u_clear * Fc;
        col += environment(R, L, rc) * Fc * u_clear;
        col += u_sun * ggx(NH, rc * rc * rc * rc) * Fc * NL * 0.25 * u_clear;
    }
    // 6. a thin bright rim on the edges facing away from us, so dark parts keep their outline
    col += pow(1.0 - NV, 3.0) * u_sky * 0.12 * (0.4 + 0.6 * up);
    col = aces(col * 1.05);
    gl_FragColor = vec4(pow(col, vec3(1.0 / 2.2)), u_alpha);
})";

struct Shader {
    GLuint prog = 0;  bool tried = false;  std::string log;
    GLint u_base, u_metal, u_rough, u_weave, u_clear, u_light, u_up, u_sun, u_sky, u_gnd, u_alpha;
    static GLuint compile(GLenum type, const char* src, std::string& log) {
        GLuint s = glCreateShader(type);  glShaderSource(s, 1, &src, nullptr);  glCompileShader(s);
        GLint ok = 0;  glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
        if (!ok) { char b[2048];  glGetShaderInfoLog(s, sizeof b, nullptr, b);  log += b;  return 0; }
        return s;
    }
    bool build() {
        if (tried) return prog != 0;
        tried = true;
        GLuint v = compile(GL_VERTEX_SHADER, VERT, log), f = compile(GL_FRAGMENT_SHADER, FRAG, log);
        if (!v || !f) return false;
        prog = glCreateProgram();  glAttachShader(prog, v);  glAttachShader(prog, f);  glLinkProgram(prog);
        GLint ok = 0;  glGetProgramiv(prog, GL_LINK_STATUS, &ok);
        if (!ok) { char b[2048];  glGetProgramInfoLog(prog, sizeof b, nullptr, b);  log += b;  prog = 0;  return false; }
        u_base = glGetUniformLocation(prog, "u_base");  u_metal = glGetUniformLocation(prog, "u_metal");  u_rough = glGetUniformLocation(prog, "u_rough");
        u_weave = glGetUniformLocation(prog, "u_weave");  u_clear = glGetUniformLocation(prog, "u_clear");  u_light = glGetUniformLocation(prog, "u_light");  u_up = glGetUniformLocation(prog, "u_up");
        u_sun = glGetUniformLocation(prog, "u_sun");  u_sky = glGetUniformLocation(prog, "u_sky");  u_gnd = glGetUniformLocation(prog, "u_gnd");  u_alpha = glGetUniformLocation(prog, "u_alpha");
        return true;
    }
};
inline Shader& shader() { static Shader s;  return s; }

// Turn on the shader. Call this with the CAMERA matrix still on top of the matrix stack, before moving to the model:
// the sun and "up" are given in world directions (GL axes: x right, y up, z toward the viewer) and are turned into the camera's frame here.
inline bool begin(const float sun_dir_world[3], float alpha = 1.0f) {
    Shader& S = shader();  if (!S.build()) return false;
    GLfloat M[16];  glGetFloatv(GL_MODELVIEW_MATRIX, M);
    auto eye = [&](const float* d, float* o) { o[0] = M[0] * d[0] + M[4] * d[1] + M[8] * d[2];  o[1] = M[1] * d[0] + M[5] * d[1] + M[9] * d[2];  o[2] = M[2] * d[0] + M[6] * d[1] + M[10] * d[2]; };
    const float up[3] = {0, 1, 0};  float L[3], U[3];  eye(sun_dir_world, L);  eye(up, U);
    glUseProgram(S.prog);
    glUniform3f(S.u_light, L[0], L[1], L[2]);  glUniform3f(S.u_up, U[0], U[1], U[2]);
    glUniform3f(S.u_sun, 3.2f, 3.0f, 2.7f);  glUniform3f(S.u_sky, 0.45f, 0.62f, 0.95f);  glUniform3f(S.u_gnd, 0.16f, 0.20f, 0.12f);
    glUniform1f(S.u_alpha, alpha);
    return true;
}
inline void end() { glUseProgram(0); }

// Draw every shape of the model with the matrix that is on top of the stack now.
inline void draw(const Model& m) {
    Shader& S = shader();
    glEnableClientState(GL_VERTEX_ARRAY);  glEnableClientState(GL_NORMAL_ARRAY);
    for (const Prim& p : m.prims) {
        glUniform3f(S.u_base, p.base[0], p.base[1], p.base[2]);  glUniform1f(S.u_metal, p.metal);  glUniform1f(S.u_rough, p.rough);  glUniform1f(S.u_weave, p.weave ? 1.0f : 0.0f);  glUniform1f(S.u_clear, p.clear);
        glBindBuffer(GL_ARRAY_BUFFER, p.vbo);  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, p.ibo);
        glVertexPointer(3, GL_FLOAT, 6 * sizeof(float), (void*)0);  glNormalPointer(GL_FLOAT, 6 * sizeof(float), (void*)(3 * sizeof(float)));
        glDrawElements(GL_TRIANGLES, (GLsizei)p.idx.size(), GL_UNSIGNED_INT, (void*)0);
    }
    glBindBuffer(GL_ARRAY_BUFFER, 0);  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    glDisableClientState(GL_VERTEX_ARRAY);  glDisableClientState(GL_NORMAL_ARRAY);
}

// Draw every shape with plain colour and no lighting (used for the shadow: the same triangles, squashed flat onto the ground).
// Call it with no shader active; set the colour with glColor before.
inline void draw_flat(const Model& m) {
    glEnableClientState(GL_VERTEX_ARRAY);
    for (const Prim& p : m.prims) {
        glBindBuffer(GL_ARRAY_BUFFER, p.vbo);  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, p.ibo);
        glVertexPointer(3, GL_FLOAT, 6 * sizeof(float), (void*)0);
        glDrawElements(GL_TRIANGLES, (GLsizei)p.idx.size(), GL_UNSIGNED_INT, (void*)0);
    }
    glBindBuffer(GL_ARRAY_BUFFER, 0);  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    glDisableClientState(GL_VERTEX_ARRAY);
}

}  // namespace glb
