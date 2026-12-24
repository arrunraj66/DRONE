// The HITL link and the board's code, with no serial port: frames are passed in memory.
#include <cmath>
#include <cstring>
#include "check.h"
#include "hitl_app.h"

int main() {
    uint8_t w[hitl::MAX_WIRE];  const uint8_t data[6] = {0, 1, 0, 0, 255, 0};
    const size_t n = hitl::encode(hitl::ACT, 7, data, 6, w);
    hitl::Decoder d;  bool got = false;
    for (size_t i = 0; i < n; ++i) got = d.feed(w[i]);
    CHECK(got && d.seq == 7 && d.len == 6 && std::memcmp(d.payload(), data, 6) == 0, "a frame with zeros survives the trip");
    w[3] ^= 0x10;  got = false;
    for (size_t i = 0; i < n; ++i) got = d.feed(w[i]) || got;
    CHECK(!got && d.bad == 1, "a damaged frame is thrown away");

    static HitlApp app;  uint8_t out[hitl::MAX_WIRE];  hitl::Decoder back;  hitl::ActMsg a{};
    auto send = [&](uint8_t type, const void* p, size_t len) {
        const size_t k = hitl::encode(type, 1, p, len, w);  bool ok = false;
        for (size_t i = 0; i < k; ++i) {
            const size_t r = app.feed(w[i], out);
            for (size_t j = 0; j < r; ++j) if (back.feed(out[j])) { std::memcpy(&a, back.payload(), sizeof a);  ok = true; }
        }
        return ok;
    };
    hitl::SensorMsg m{};  m.t_us = 2500;  m.accel[2] = -9.80665f;  m.throttle = 0.4f;
    CHECK(!send(hitl::SENSORS, &m, sizeof m), "no configuration yet: no answer");
    hitl::CfgMsg c{};  c.hover = 0.4;  c.climb = 0.5;  c.mag_q[0] = 1;
    const MixerTable t;  for (int i = 0; i < 4; ++i) { c.mix[i] = t.roll[i];  c.mix[4 + i] = t.pitch[i];  c.mix[8 + i] = t.yaw[i]; }
    CHECK(send(hitl::CFG, &c, sizeof c) && !a.armed, "configured, and disarmed");
    CHECK(send(hitl::SENSORS, &m, sizeof m) && a.motor[0] == 0, "disarmed: motors stopped");
    m.t_us += 2500;  m.armed = 1;  m.waiting = 1;
    CHECK(send(hitl::SENSORS, &m, sizeof m) && a.armed && a.waiting && a.motor[0] > 0 && a.motor[0] < 0.1f, "armed: idle only");
    m.t_us += 2500;  m.waiting = 0;  m.mode = (uint8_t)Flight::Mode::TakingOff;  m.target_m = 3;
    CHECK(send(hitl::SENSORS, &m, sizeof m) && a.armed && !a.waiting, "take off");
    app.link_lost();
    CHECK(!app.armed(), "silence on the link disarms");
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
