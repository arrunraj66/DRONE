#include <cstdio>
#include "mixer.h"

static void show(const char* name, MixResult r) {
    std::printf("%-22s fr %.3f  rl %.3f  fl %.3f  rr %.3f   limited=%d\n", name, r.u[0], r.u[1], r.u[2], r.u[3], r.limited);
}

int main() {
    MixerTable t;
    show("throttle only",   mix(t, 0.50, 0.00, 0.00, 0.00, 0.05));
    show("roll push 0.05",  mix(t, 0.50, 0.05, 0.00, 0.00, 0.05));
    show("pitch push 0.05", mix(t, 0.50, 0.00, 0.05, 0.00, 0.05));
    show("yaw push 0.05",   mix(t, 0.50, 0.00, 0.00, 0.05, 0.05));
    show("too big: roll 0.3, throttle 0.95", mix(t, 0.95, 0.30, 0.00, 0.00, 0.05));
}
