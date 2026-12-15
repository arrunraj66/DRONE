// baro_viewer: a window that shows, live, what your barometer numbers do. A lift goes up and down (20 s, then repeats).
// Top picture: grey = true height, yellow = what the flight code reads. Bottom picture: the error (reading minus truth).
// Keys change the numbers IN MEMORY ONLY (your files are never touched). P prints them so you can copy them into sim_sensors.cfg.
// Usage: baro_viewer [--vehicle path] [--sim path]
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "baro_height.h"
#include "baro_model.h"
#include "sensors.h"

static double true_height(double t) {            // same lift as show_baro
    if (t < 2) return 0;
    if (t < 7) return 2.0 * (t - 2);
    if (t < 10) return 10;
    if (t < 15) return 10 - 2.0 * (t - 10);
    return 0;
}
struct Pt { float t, truth, reading; };

static GLFWwindow* g_win;
static bool pressed_once(int key) {               // true once per key press
    static bool was[GLFW_KEY_LAST + 1] = {};
    const bool now = glfwGetKey(g_win, key) == GLFW_PRESS;
    const bool hit = now && !was[key];
    was[key] = now;
    return hit;
}
static void up(double& v, double floor_value) { v = v <= 0 ? floor_value : v * 1.5; }
static void down(double& v, double floor_value) { v /= 1.5; if (v < floor_value) v = 0; }

static void panel_grid(float x0, float y0, float x1, float y1, int rows, int cols, float zero_frac) {
    glColor3f(0.22f, 0.22f, 0.25f);  glBegin(GL_LINES);
    for (int i = 0; i <= rows; ++i) { float y = y0 + (y1 - y0) * i / rows;  glVertex2f(x0, y);  glVertex2f(x1, y); }
    for (int i = 0; i <= cols; ++i) { float x = x0 + (x1 - x0) * i / cols;  glVertex2f(x, y0);  glVertex2f(x, y1); }
    glEnd();
    glColor3f(0.6f, 0.6f, 0.65f);  glBegin(GL_LINES);                       // the zero line
    float yz = y0 + (y1 - y0) * zero_frac;  glVertex2f(x0, yz);  glVertex2f(x1, yz);
    glEnd();
}

int main(int argc, char** argv) {
    std::string vehicle = "config/vehicle.cfg", sim = "config/sim_sensors.cfg";
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--vehicle" && i + 1 < argc) vehicle = argv[++i];
        else if (a == "--sim" && i + 1 < argc) sim = argv[++i];
        else { std::puts("usage: baro_viewer [--vehicle path] [--sim path]"); return 2; }
    }
    BaroParams bp;  double rate;  uint64_t seed;
    try { Cfg vc(vehicle), sc(sim);  bp = BaroParams::from_cfg(sc);  rate = baro_rate_from_cfg(vc);  seed = seed_from_cfg(sc); }
    catch (const std::exception& e) { std::printf("ERROR   %s\n", e.what()); return 1; }
    const BaroParams from_file = bp;
    const double slope = atmosphere::pressure_at(0, bp.ground_pa) - atmosphere::pressure_at(1, bp.ground_pa);

    if (!glfwInit()) { std::fprintf(stderr, "cannot start GLFW\n"); return 1; }
    g_win = glfwCreateWindow(1000, 700, "baro viewer", nullptr, nullptr);
    if (!g_win) { std::fprintf(stderr, "cannot open window\n"); glfwTerminate(); return 1; }
    glfwMakeContextCurrent(g_win);  glfwSwapInterval(1);

    std::puts("baro_viewer keys: N/B noise up/down, W/Q wander up/down, D/C delay up/down, S new seed, R restart, 0 back to file numbers,");
    std::puts("                  Space pause, P print the numbers, Esc quit. Your files are never changed.");

    BaroModel* chip = new BaroModel(bp, rate, seed);
    BaroHeight reader;
    std::vector<Pt> pts;
    uint64_t t_us = 0;
    bool paused = false;
    double owed_s = 0;
    auto restart = [&]() { delete chip;  chip = new BaroModel(bp, rate, seed);  reader = BaroHeight();  pts.clear();  t_us = 0;  owed_s = 0; };
    double last = glfwGetTime();

    while (!glfwWindowShouldClose(g_win)) {
        if (glfwGetKey(g_win, GLFW_KEY_ESCAPE) == GLFW_PRESS) break;
        bool changed = false;
        if (pressed_once(GLFW_KEY_N)) { up(bp.noise_pa, 0.1);  changed = true; }
        if (pressed_once(GLFW_KEY_B)) { down(bp.noise_pa, 0.1);  changed = true; }
        if (pressed_once(GLFW_KEY_W)) { up(bp.drift_pa_per_sqrt_s, 0.05);  changed = true; }
        if (pressed_once(GLFW_KEY_Q)) { down(bp.drift_pa_per_sqrt_s, 0.05);  changed = true; }
        if (pressed_once(GLFW_KEY_D)) { up(bp.delay_s, 0.005);  bp.delay_s = std::min(bp.delay_s, 1.0);  changed = true; }
        if (pressed_once(GLFW_KEY_C)) { down(bp.delay_s, 0.005);  changed = true; }
        if (pressed_once(GLFW_KEY_0)) { bp = from_file;  changed = true; }
        if (pressed_once(GLFW_KEY_S)) { seed += 1;  changed = true; }
        if (pressed_once(GLFW_KEY_R) || changed) restart();
        if (pressed_once(GLFW_KEY_SPACE)) paused = !paused;
        if (pressed_once(GLFW_KEY_P))
            std::printf("baro.noise_pa = %.3f\nbaro.drift_pa_per_sqrt_s = %.3f\nbaro.delay_s = %.4f\n", bp.noise_pa, bp.drift_pa_per_sqrt_s, bp.delay_s);

        const double now = glfwGetTime();
        double dt = std::min(0.05, now - last);  last = now;
        if (!paused) {
            owed_s += dt;                                                   // time not yet simulated (never thrown away)
            while (owed_s >= 0.0025) {                                      // the flight loop at 400 Hz
                owed_s -= 0.0025;  t_us += 2500;
                const double ts = (double)t_us * 1e-6, h = true_height(ts);
                if (chip->update(t_us, h)) {
                    reader.update(chip->sample());
                    if (reader.ready()) pts.push_back({(float)(chip->sample().t_us * 1e-6), (float)h, (float)reader.height_m()});
                }
                if (t_us >= 20000000ULL) { restart(); break; }
            }
        }

        char title[300];
        std::snprintf(title, sizeof title, "baro viewer  t=%4.1f s | noise %.2f Pa (%.2f m)  wander %.2f  delay %.3f s  seed %llu | N/B noise  W/Q wander  D/C delay  S seed  R restart  0 file  P print  Space pause%s",
                      (double)t_us * 1e-6, bp.noise_pa, bp.noise_pa / slope, bp.drift_pa_per_sqrt_s, bp.delay_s, (unsigned long long)seed, paused ? "  [PAUSED]" : "");
        glfwSetWindowTitle(g_win, title);

        int w, h;  glfwGetFramebufferSize(g_win, &w, &h);
        glViewport(0, 0, w, h);  glClearColor(0.08f, 0.08f, 0.10f, 1);  glClear(GL_COLOR_BUFFER_BIT);
        glMatrixMode(GL_PROJECTION);  glLoadIdentity();  glOrtho(0, 1000, 0, 700, -1, 1);
        glMatrixMode(GL_MODELVIEW);  glLoadIdentity();

        // top panel: height -1 to 11 m
        const float L = 40, R = 980, T0 = 380, T1 = 680, B0 = 20, B1 = 330;
        panel_grid(L, T0, R, T1, 12, 20, 1.0f / 12);
        auto X = [&](float t) { return L + (R - L) * t / 20.0f; };
        glLineWidth(3);  glColor3f(0.6f, 0.6f, 0.6f);  glBegin(GL_LINE_STRIP);
        for (const auto& p : pts) glVertex2f(X(p.t), T0 + (T1 - T0) * (p.truth + 1) / 12.0f);
        glEnd();
        glLineWidth(1.5f);  glColor3f(1.0f, 0.85f, 0.2f);  glBegin(GL_LINE_STRIP);
        for (const auto& p : pts) glVertex2f(X(p.t), T0 + (T1 - T0) * (p.reading + 1) / 12.0f);
        glEnd();
        // bottom panel: error -1 to +1 m
        panel_grid(L, B0, R, B1, 8, 20, 0.5f);
        glLineWidth(1.5f);  glColor3f(0.3f, 0.8f, 1.0f);  glBegin(GL_LINE_STRIP);
        for (const auto& p : pts) glVertex2f(X(p.t), B0 + (B1 - B0) * ((p.reading - p.truth) + 1) / 2.0f);
        glEnd();
        // the time marker
        glColor3f(0.9f, 0.3f, 0.3f);  glBegin(GL_LINES);
        glVertex2f(X((float)(t_us * 1e-6)), B0);  glVertex2f(X((float)(t_us * 1e-6)), T1);
        glEnd();
        glLineWidth(1);

        glfwSwapBuffers(g_win);  glfwPollEvents();
    }
    delete chip;  glfwTerminate();
    return 0;
}
