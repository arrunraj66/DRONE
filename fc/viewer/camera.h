// camera.h: where the camera is and which way it looks. Pure maths, no OpenGL in here.
// Viewer axes: x = east (right), y = up, z = toward you (so north is -z).
#pragma once
#include <algorithm>
#include <cmath>

struct Camera {
    float x = 0, y = 2.5f, z = 8;      // position in metres
    float yaw = 0;                      // degrees, 0 = looking north (-z), positive = turned left
    float pitch = -15;                  // degrees, 0 = level, positive = looking up
};

struct Keys {                           // which keys are held down right now
    bool forward = false, back = false, left = false, right = false;   // W S A D: move
    bool up = false, down = false;                                      // R F: rise, sink
    bool turn_left = false, turn_right = false, look_up = false, look_down = false;   // arrow keys
};

inline void step_camera(Camera& c, const Keys& k, float dt) {
    const float move_speed = 5.0f;      // metres per second
    const float turn_speed = 90.0f;     // degrees per second
    const float rad = 3.14159265f / 180.0f;

    // turning
    if (k.turn_left)  c.yaw   += turn_speed * dt;
    if (k.turn_right) c.yaw   -= turn_speed * dt;
    if (k.look_up)    c.pitch += turn_speed * dt;
    if (k.look_down)  c.pitch -= turn_speed * dt;
    c.pitch = std::max(-89.0f, std::min(89.0f, c.pitch));     // never flip upside down

    // moving: "forward" and "right" on the ground, from where we are looking
    float fx = -std::sin(c.yaw * rad), fz = -std::cos(c.yaw * rad);
    float rx =  std::cos(c.yaw * rad), rz = -std::sin(c.yaw * rad);
    float step = move_speed * dt;
    if (k.forward) { c.x += fx * step; c.z += fz * step; }
    if (k.back)    { c.x -= fx * step; c.z -= fz * step; }
    if (k.right)   { c.x += rx * step; c.z += rz * step; }
    if (k.left)    { c.x -= rx * step; c.z -= rz * step; }
    if (k.up)      c.y += step;
    if (k.down)    c.y -= step;
    c.y = std::max(0.2f, c.y);                                 // stay above the ground
}
