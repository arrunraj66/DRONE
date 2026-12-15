// drone_photo: takes PICTURES of your drone, in every look (model and colours), and saves them as PNG files. No window stays open.
// The motor positions come from your vehicle.cfg, so the pictures show YOUR vehicle's size and shape.
// Usage: drone_photo [--vehicle path] [--model n] [--theme n] [--yaw deg] [--pitch deg] [--size WxH] [--out file.png] [--all dir] [--sheet file.png]
//   --model 1..5 (1 camera drone, 2 racer, 3 ducted whoop, 4 heavy lift, 5 real PX4 X500 mesh; 0 is the old wireframe, not drawn here)   --theme 0..3 (colours)
//   --all dir   writes dir/drone_<model>_<colours>.png for every look (16 pictures)
//   --sheet f   writes ONE picture with every model (columns) in every colour (rows)
#include <GLFW/glfw3.h>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>
#include "drone_draw.h"

// ---- a tiny PNG writer (no compression: big files, but no library needed) ----
static uint32_t crc_table[256];
static void make_crc() { for (uint32_t n = 0; n < 256; ++n) { uint32_t c = n; for (int k = 0; k < 8; ++k) c = c & 1 ? 0xedb88320u ^ (c >> 1) : c >> 1;  crc_table[n] = c; } }
static uint32_t crc32_of(const uint8_t* d, size_t n, uint32_t c = 0xffffffffu) { for (size_t i = 0; i < n; ++i) c = crc_table[(c ^ d[i]) & 0xff] ^ (c >> 8);  return c; }
static void put32(std::vector<uint8_t>& v, uint32_t x) { v.push_back(x >> 24);  v.push_back(x >> 16);  v.push_back(x >> 8);  v.push_back(x); }
static void chunk(FILE* f, const char* type, const std::vector<uint8_t>& data) {
    std::vector<uint8_t> b;  put32(b, (uint32_t)data.size());  b.insert(b.end(), type, type + 4);  b.insert(b.end(), data.begin(), data.end());
    const uint32_t c = crc32_of(b.data() + 4, b.size() - 4) ^ 0xffffffffu;  put32(b, c);  std::fwrite(b.data(), 1, b.size(), f);
}
static bool write_png(const std::string& path, const std::vector<uint8_t>& rgb, int w, int h) {   // rgb rows from the TOP
    make_crc();
    FILE* f = std::fopen(path.c_str(), "wb");  if (!f) return false;
    const uint8_t sig[8] = {137, 80, 78, 71, 13, 10, 26, 10};  std::fwrite(sig, 1, 8, f);
    std::vector<uint8_t> ihdr;  put32(ihdr, w);  put32(ihdr, h);  ihdr.push_back(8);  ihdr.push_back(2);  ihdr.push_back(0);  ihdr.push_back(0);  ihdr.push_back(0);
    chunk(f, "IHDR", ihdr);
    std::vector<uint8_t> raw;                                          // each row starts with a filter byte 0
    for (int y = 0; y < h; ++y) { raw.push_back(0);  raw.insert(raw.end(), rgb.begin() + (size_t)y * w * 3, rgb.begin() + (size_t)(y + 1) * w * 3); }
    std::vector<uint8_t> z = {0x78, 0x01};                              // zlib header, then "stored" blocks of at most 65535 bytes
    for (size_t pos = 0; pos < raw.size(); ) {
        const size_t n = std::min<size_t>(65535, raw.size() - pos);  const bool last = pos + n >= raw.size();
        z.push_back(last ? 1 : 0);  z.push_back(n & 0xff);  z.push_back(n >> 8);  z.push_back(~n & 0xff);  z.push_back((~n >> 8) & 0xff);
        z.insert(z.end(), raw.begin() + pos, raw.begin() + pos + n);  pos += n;
    }
    uint32_t a = 1, b = 0;  for (uint8_t c : raw) { a = (a + c) % 65521;  b = (b + a) % 65521; }
    put32(z, (b << 16) | a);
    chunk(f, "IDAT", z);  chunk(f, "IEND", {});  std::fclose(f);  return true;
}

static void look_at(double ex, double ey, double ez, double tx, double ty, double tz) {
    double fx = tx - ex, fy = ty - ey, fz = tz - ez;  const double fl = std::sqrt(fx * fx + fy * fy + fz * fz);  fx /= fl;  fy /= fl;  fz /= fl;
    double sx = fy * 0 - fz * 1, sy = fz * 0 - fx * 0, sz = fx * 1 - fy * 0;      // forward x up(0,1,0)
    const double sl = std::sqrt(sx * sx + sy * sy + sz * sz);  sx /= sl;  sy /= sl;  sz /= sl;
    const double ux = sy * fz - sz * fy, uy = sz * fx - sx * fz, uz = sx * fy - sy * fx;
    const float m[16] = {(float)sx, (float)ux, (float)-fx, 0, (float)sy, (float)uy, (float)-fy, 0, (float)sz, (float)uz, (float)-fz, 0, 0, 0, 0, 1};
    glMultMatrixf(m);  glTranslatef((float)-ex, (float)-ey, (float)-ez);
}

// Draw one picture of the drone into the current framebuffer region (x0, y0, w, h), looking from yaw/pitch degrees around it.
static void render(const dm::Rig& rig, int model, int theme, double yaw_deg, double pitch_deg, int x0, int y0, int w, int h) {
    glViewport(x0, y0, w, h);  glScissor(x0, y0, w, h);  glEnable(GL_SCISSOR_TEST);
    glClearColor(0.60f, 0.80f, 0.95f, 1);  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glDisable(GL_SCISSOR_TEST);
    glEnable(GL_DEPTH_TEST);
    glMatrixMode(GL_PROJECTION);  glLoadIdentity();
    const double near_d = 0.05, top = near_d * std::tan(30.0 * 3.14159265358979 / 180.0), right = top * (double)w / h;
    glFrustum(-right, right, -top, top, near_d, 200);
    glMatrixMode(GL_MODELVIEW);  glLoadIdentity();
    const double S = dm::nearest_spacing(rig), height = 0.55 * S + 0.25;
    const double dist = (model == dm::X500 ? 3.4 : 2.2) * S, yaw = yaw_deg * 3.14159265358979 / 180, pitch = pitch_deg * 3.14159265358979 / 180;
    const double aim = height + (model == dm::X500 ? 0.35 * S : 0.0);   // the real mesh has tall legs: aim a little higher
    look_at(dist * std::cos(pitch) * std::sin(yaw), aim + dist * std::sin(pitch), dist * std::cos(pitch) * std::cos(yaw), 0, aim, 0);
    // a sky-to-horizon feel: the ground is a filled square, far away it meets the sky colour
    dm::draw_ground();
    dd::draw_any(model, theme, rig, Vec3{0, 0, -height}, Quat{1, 0, 0, 0});
}

int main(int argc, char** argv) {
    std::string vehicle = "config/vehicle.cfg", out = "drone.png", all_dir, sheet;
    int model = dm::CAMERA, theme = 0, W = 1000, H = 700;  double yaw = 35, pitch = 22;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--vehicle" && i + 1 < argc) vehicle = argv[++i];
        else if (a == "--model" && i + 1 < argc) model = std::atoi(argv[++i]);
        else if (a == "--theme" && i + 1 < argc) theme = std::atoi(argv[++i]);
        else if (a == "--yaw" && i + 1 < argc) yaw = std::atof(argv[++i]);
        else if (a == "--pitch" && i + 1 < argc) pitch = std::atof(argv[++i]);
        else if (a == "--size" && i + 1 < argc) { if (std::sscanf(argv[++i], "%dx%d", &W, &H) != 2) { std::puts("ERROR   --size must look like 1000x700"); return 2; } }
        else if (a == "--out" && i + 1 < argc) out = argv[++i];
        else if (a == "--all" && i + 1 < argc) all_dir = argv[++i];
        else if (a == "--sheet" && i + 1 < argc) sheet = argv[++i];
        else { std::puts("usage: drone_photo [--vehicle path] [--model n] [--theme n] [--yaw deg] [--pitch deg] [--size WxH] [--out file.png] [--all dir] [--sheet file.png]"); return 2; }
    }
    if (model < 1 || model >= dm::N_MODELS || theme < 0 || theme >= dm::N_THEMES || W < 100 || H < 100 || W > 4000 || H > 4000) { std::puts("ERROR   --model must be 1..5, --theme 0..3, size 100..4000"); return 2; }
    dm::Rig rig{};
    try {
        const QuadParams qp = QuadParams::from_cfg(Cfg(vehicle));
        for (int i = 0; i < 4; ++i) { rig.mx[i] = qp.x[i];  rig.my[i] = qp.y[i];  rig.spin[i] = qp.spin[i];  rig.w[i] = 160;  rig.angle[i] = 0.35 + 0.9 * i; }
    } catch (const std::exception& e) { std::printf("ERROR   %s\n", e.what());  return 1; }

    if (!glfwInit()) { std::puts("ERROR   cannot start GLFW");  return 1; }
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);  glfwWindowHint(GLFW_SAMPLES, 4);
    const int sheet_w = (dm::N_MODELS - 1) * 480, sheet_h = 4 * 320;                                   // one cell is 480 x 320
    const int FW = sheet.empty() ? W : sheet_w, FH = sheet.empty() ? H : sheet_h;
    GLFWwindow* win = glfwCreateWindow(FW, FH, "drone_photo", nullptr, nullptr);
    if (!win) { std::puts("ERROR   cannot open a (hidden) window for drawing");  glfwTerminate();  return 1; }
    glfwMakeContextCurrent(win);  glEnable(GL_MULTISAMPLE);
    int fw, fh;  glfwGetFramebufferSize(win, &fw, &fh);

    auto grab = [&](const std::string& path) -> bool {
        std::vector<uint8_t> px((size_t)fw * fh * 3), flipped((size_t)fw * fh * 3);
        glReadBuffer(GL_BACK);  glPixelStorei(GL_PACK_ALIGNMENT, 1);  glReadPixels(0, 0, fw, fh, GL_RGB, GL_UNSIGNED_BYTE, px.data());
        for (int y = 0; y < fh; ++y) std::memcpy(&flipped[(size_t)y * fw * 3], &px[(size_t)(fh - 1 - y) * fw * 3], (size_t)fw * 3);
        if (!write_png(path, flipped, fw, fh)) { std::printf("ERROR   cannot write %s\n", path.c_str());  return false; }
        std::printf("wrote %s (%d x %d)\n", path.c_str(), fw, fh);  return true;
    };
    int status = 0;
    if (!sheet.empty()) {
        for (int m = 1; m < dm::N_MODELS; ++m) for (int t = 0; t < dm::N_THEMES; ++t) render(rig, m, t, yaw, pitch, (m - 1) * (fw / (dm::N_MODELS - 1)), (dm::N_THEMES - 1 - t) * (fh / 4), fw / (dm::N_MODELS - 1), fh / 4);
        if (!grab(sheet)) status = 1;
    } else if (!all_dir.empty()) {
        std::filesystem::create_directories(all_dir);
        for (int m = 1; m < dm::N_MODELS; ++m) for (int t = 0; t < dm::N_THEMES; ++t) {
            render(rig, m, t, yaw, pitch, 0, 0, fw, fh);
            std::string name = std::string(dm::MODEL_NAMES[m]) + "_" + dm::THEME_NAMES[t];
            for (char& c : name) if (c == ' ') c = '_';
            for (char& c : name) c = (char)std::tolower((unsigned char)c);
            if (!grab(all_dir + "/drone_" + name + ".png")) status = 1;
        }
    } else {
        render(rig, model, theme, yaw, pitch, 0, 0, fw, fh);
        if (!grab(out)) status = 1;
    }
    glfwTerminate();
    return status;
}
