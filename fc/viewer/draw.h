// draw.h: the OpenGL drawing helpers shared by the viewers (moved out of main.cpp, unchanged).
#pragma once
#include <GLFW/glfw3.h>
#include "frames.h"
#include "quadsim.h"        // from ../sim/quadsim (also brings in quat.h, vec3.h, cfg.h)

// Draw a flat grid on the ground (y = 0): lines every 1 metre, from -size to +size.
inline void draw_grid(int size) {
    glColor3f(0.35f, 0.45f, 0.35f);
    glBegin(GL_LINES);
    for (int i = -size; i <= size; ++i) {
        glVertex3f((float)i, 0, (float)-size);  glVertex3f((float)i, 0, (float)size);   // line along z
        glVertex3f((float)-size, 0, (float)i);  glVertex3f((float)size, 0, (float)i);   // line along x
    }
    glEnd();
}

// Three coloured lines at the origin: red = east (+x), green = up (+y), blue = north (-z).
inline void draw_axes() {
    glLineWidth(3);
    glBegin(GL_LINES);
    glColor3f(1, 0, 0);  glVertex3f(0, 0, 0);  glVertex3f(2, 0, 0);
    glColor3f(0, 0.7f, 0); glVertex3f(0, 0, 0); glVertex3f(0, 2, 0);
    glColor3f(0, 0, 1);  glVertex3f(0, 0, 0);  glVertex3f(0, 0, -2);
    glEnd();
    glLineWidth(1);
}

// One point of the model: rotate it with the drone's attitude, move it to the drone's position, convert to viewer axes.
inline void vertex(Vec3 p_body, Vec3 pos_ned, Quat q) {
    GlPoint g = ned_to_gl(rotate(q, p_body) + pos_ned);
    glVertex3f(g.x, g.y, g.z);
}

// The drone is drawn from the SAME motor positions the simulator uses (they come from derived.cfg).
inline void draw_drone(const QuadParams& p, Vec3 pos_ned, Quat q) {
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
