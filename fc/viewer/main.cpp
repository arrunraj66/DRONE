// Viewer step 7: the drone is moved by the simulator (quadsim). Pick a scenario with keys 1 to 5.
#include <GLFW/glfw3.h>
#include <cmath>
#include <cstdio>
#include "camera.h"
#include "frames.h"
#include "quadsim.h"        // from ../sim/quadsim (also brings in quat.h, vec3.h, cfg.h)

// Draw a flat grid on the ground (y = 0): lines every 1 metre, from -size to +size.
static void draw_grid(int size) {
    glColor3f(0.35f, 0.45f, 0.35f);
    glBegin(GL_LINES);
    for (int i = -size; i <= size; ++i) {
        glVertex3f((float)i, 0, (float)-size);  glVertex3f((float)i, 0, (float)size);   // line along z
        glVertex3f((float)-size, 0, (float)i);  glVertex3f((float)size, 0, (float)i);   // line along x
    }
    glEnd();
}

// Three coloured lines at the origin: red = east (+x), green = up (+y), blue = north (-z).
static void draw_axes() {
    glLineWidth(3);
    glBegin(GL_LINES);
    glColor3f(1, 0, 0);  glVertex3f(0, 0, 0);  glVertex3f(2, 0, 0);
    glColor3f(0, 0.7f, 0); glVertex3f(0, 0, 0); glVertex3f(0, 2, 0);
    glColor3f(0, 0, 1);  glVertex3f(0, 0, 0);  glVertex3f(0, 0, -2);
    glEnd();
    glLineWidth(1);
}

// One point of the model: rotate it with the drone's attitude, move it to the drone's position, convert to viewer axes.
static void vertex(Vec3 p_body, Vec3 pos_ned, Quat q) {
    GlPoint g = ned_to_gl(rotate(q, p_body) + pos_ned);
    glVertex3f(g.x, g.y, g.z);
}

// The drone is drawn from the SAME motor positions the simulator uses (they come from derived.cfg).
static void draw_drone(const QuadParams& p, Vec3 pos_ned, Quat q) {
    glLineWidth(4);
    glBegin(GL_LINES);                              // arms: front orange, rear grey
    for (int i = 0; i < 4; ++i) {
        if (p.x[i] > 0) glColor3f(1.0f, 0.55f, 0.0f); else glColor3f(0.3f, 0.3f, 0.3f);
        vertex({0, 0, 0}, pos_ned, q);
        vertex({p.x[i], p.y[i], 0}, pos_ned, q);
    }
    glEnd();
    const double h = 0.05;                          // motors: green = counter-clockwise, purple = clockwise
    for (int i = 0; i < 4; ++i) {
        if (p.spin[i] > 0) glColor3f(0.1f, 0.7f, 0.2f); else glColor3f(0.6f, 0.2f, 0.7f);
        glBegin(GL_LINE_LOOP);
        vertex({p.x[i] + h, p.y[i] + h, 0}, pos_ned, q);
        vertex({p.x[i] + h, p.y[i] - h, 0}, pos_ned, q);
        vertex({p.x[i] - h, p.y[i] - h, 0}, pos_ned, q);
        vertex({p.x[i] - h, p.y[i] + h, 0}, pos_ned, q);
        glEnd();
    }
    glLineWidth(1);                                 // a thin line down to the ground shows the height
    glColor3f(0.2f, 0.2f, 0.2f);
    glBegin(GL_LINES);
    GlPoint a = ned_to_gl(pos_ned), b = ned_to_gl({pos_ned.x, pos_ned.y, 0});
    glVertex3f(a.x, a.y, a.z);  glVertex3f(b.x, b.y, b.z);
    glEnd();
}

static Keys read_keys(GLFWwindow* win) {
    auto down = [&](int key) { return glfwGetKey(win, key) == GLFW_PRESS; };
    Keys k;
    k.forward = down(GLFW_KEY_W);   k.back = down(GLFW_KEY_S);
    k.left = down(GLFW_KEY_A);      k.right = down(GLFW_KEY_D);
    k.up = down(GLFW_KEY_R);        k.down = down(GLFW_KEY_F);
    k.turn_left = down(GLFW_KEY_LEFT);  k.turn_right = down(GLFW_KEY_RIGHT);
    k.look_up = down(GLFW_KEY_UP);      k.look_down = down(GLFW_KEY_DOWN);
    return k;
}

// ---- scenarios: what the four motors are told to do ----
// Motor order (from derived.cfg): 0 front_right, 1 rear_left, 2 front_left, 3 rear_right.
static const char* SCENARIO_NAMES[] = {"", "1 free fall (motors off)", "2 hover", "3 front motors harder",
                                       "4 right motors harder", "5 counter-clockwise motors harder"};

static std::array<double, 4> motor_commands(int scenario, double hover) {
    const double tilt = 0.01;                       // a push of 1 percent throttle (even this tips it past 90 degrees in under a second)
    const double twist = 0.03;                      // 3 percent for the yaw test, which reacts more slowly
    switch (scenario) {
        case 1:  return {0, 0, 0, 0};
        case 3:  return {hover + tilt, hover - tilt, hover + tilt, hover - tilt};     // front up, rear down
        case 4:  return {hover + tilt, hover - tilt, hover - tilt, hover + tilt};     // right up, left down
        case 5:  return {hover + twist, hover + twist, hover - twist, hover - twist}; // CCW up, CW down
        default: return {hover, hover, hover, hover};                                 // 2: plain hover
    }
}

int main(int argc, char** argv) {
    const char* cfg_path = argc > 1 ? argv[1] : "../derived.cfg";
    Cfg cfg(cfg_path);                              // stops with a clear message if the file is missing
    QuadParams params = QuadParams::from_cfg(cfg);
    const double hover = cfg.num("hover_throttle");

    if (!glfwInit()) { std::fprintf(stderr, "cannot start GLFW\n"); return 1; }
    GLFWwindow* win = glfwCreateWindow(1000, 700, "quad viewer", nullptr, nullptr);
    if (!win) { std::fprintf(stderr, "cannot open window\n"); glfwTerminate(); return 1; }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    glEnable(GL_DEPTH_TEST);

    Camera cam;                                     // start 7 m back, 2 m up
    cam.x = 0; cam.y = 2.0f; cam.z = 7; cam.pitch = -8;

    QuadSim sim(params);
    int scenario = 2;
    double sim_time = 0, accumulator = 0;
    bool on_ground = false;
    auto restart = [&]() {                          // put the drone back at the start of the chosen scenario
        sim = QuadSim(params);
        sim.s.pos = {0, 0, scenario == 1 ? -5.0 : -1.0};              // free fall starts 5 m up, others 1 m
        if (scenario != 1) sim.set_motor_speed_to(hover);             // motors already spinning, no start-up lag
        sim_time = 0;  accumulator = 0;  on_ground = false;
    };
    restart();

    bool was_down[GLFW_KEY_LAST + 1] = {};
    auto pressed_once = [&](int key) {              // true only on the frame the key goes down
        bool now_down = glfwGetKey(win, key) == GLFW_PRESS;
        bool fire = now_down && !was_down[key];
        was_down[key] = now_down;
        return fire;
    };

    double last = glfwGetTime();
    while (!glfwWindowShouldClose(win)) {
        if (glfwGetKey(win, GLFW_KEY_ESCAPE) == GLFW_PRESS) break;

        double now = glfwGetTime();
        double dt = now - last;
        last = now;
        step_camera(cam, read_keys(win), (float)dt);

        for (int k = 1; k <= 5; ++k)
            if (pressed_once(GLFW_KEY_0 + k)) { scenario = k; restart(); }
        if (pressed_once(GLFW_KEY_SPACE)) restart();

        // advance the simulator by the real time that passed, in 1 ms steps (hold M for slow motion)
        double speed = glfwGetKey(win, GLFW_KEY_M) == GLFW_PRESS ? 0.2 : 1.0;
        accumulator += std::min(dt, 0.05) * speed;
        const double STEP = 0.001;
        auto cmd = motor_commands(scenario, hover);
        while (accumulator >= STEP && !on_ground) {
            sim.step(cmd, STEP);
            sim_time += STEP;
            accumulator -= STEP;
            if (sim.s.pos.z > 0) { sim.s.pos.z = 0; on_ground = true; }   // the simulator has no ground yet: we just stop
        }

        Euler e = to_euler(sim.s.q);
        const double r2d = 180.0 / 3.14159265358979;
        char title[200];
        std::snprintf(title, sizeof title, "%s | t %.2f s | height %.2f m | roll %.0f pitch %.0f yaw %.0f%s",
                      SCENARIO_NAMES[scenario], sim_time, -sim.s.pos.z, e.roll * r2d, e.pitch * r2d, e.yaw * r2d,
                      on_ground ? " | ON THE GROUND (Space = restart)" : "");
        glfwSetWindowTitle(win, title);

        int w, h;
        glfwGetFramebufferSize(win, &w, &h);
        glViewport(0, 0, w, h);
        glClearColor(0.53f, 0.81f, 0.92f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        const double fov_deg = 60, near_d = 0.1, far_d = 200;
        double top = near_d * std::tan(fov_deg * 3.14159265358979 / 360.0);
        double right = top * (double)w / (double)h;
        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glFrustum(-right, right, -top, top, near_d, far_d);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        glRotatef(-cam.pitch, 1, 0, 0);
        glRotatef(-cam.yaw,   0, 1, 0);
        glTranslatef(-cam.x, -cam.y, -cam.z);

        draw_grid(20);
        draw_axes();
        draw_drone(params, sim.s.pos, sim.s.q);

        glfwSwapBuffers(win);
        glfwPollEvents();
    }
    glfwTerminate();
    return 0;
}
