#include <cmath>
#include "check.h"
#include "camera.h"
static bool near(float a, float b) { return std::fabs(a - b) < 1e-3f; }
int main() {
    std::puts("camera maths");
    { Camera c; c.x = 0; c.z = 0; Keys k; k.forward = true;  step_camera(c, k, 1.0f);
      CHECK(near(c.x, 0) && near(c.z, -5), "looking north, W for 1 s moves 5 m north (z becomes -5)"); }
    { Camera c; c.x = 0; c.z = 0; c.yaw = 90; Keys k; k.forward = true;  step_camera(c, k, 1.0f);
      CHECK(near(c.x, -5) && near(c.z, 0), "turned left 90 degrees (looking west), W moves 5 m west (x becomes -5)"); }
    { Camera c; c.x = 0; c.z = 0; Keys k; k.right = true;  step_camera(c, k, 1.0f);
      CHECK(near(c.x, 5) && near(c.z, 0), "D moves 5 m east"); }
    { Camera c; c.y = 1; Keys k; k.down = true; step_camera(c, k, 10.0f);
      CHECK(near(c.y, 0.2f), "cannot sink below the ground"); }
    { Camera c; Keys k; k.look_up = true; step_camera(c, k, 10.0f);
      CHECK(near(c.pitch, 89), "looking up stops at 89 degrees"); }
    { Camera c; c.yaw = 0; Keys k; k.turn_left = true; step_camera(c, k, 1.0f);
      CHECK(near(c.yaw, 90), "left arrow for 1 s turns 90 degrees left"); }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
