// The flight patterns and the simulation clock.
#include <cmath>
#include "check.h"
#include "patterns.h"
#include "sim_clock.h"

int main() {
    const pattern::List n{0, 40, 40, 0}, e{0, 0, 30, 30};               // 40 m north, 30 m east
    auto g = pattern::survey(n, e, 10, 0, 8);
    CHECK(g.size() == 6, "survey: 3 lines of 2 points");
    CHECK(g.size() == 6 && std::fabs(g[0].n) < 1e-4 && std::fabs(g[1].n - 40) < 1e-4 && std::fabs(g[2].n - 40) < 1e-4, "survey: back and forth");
    CHECK(g.size() == 6 && std::fabs(g[0].e - 5) < 1e-4 && std::fabs(g[4].e - 25) < 1e-4, "survey: lines centred in the area");
    CHECK(pattern::survey(n, e, 10, 90, 8).size() == 8, "survey turned 90 degrees: 4 lines");
    auto c = pattern::corridor({0, 50}, {0, 0}, 10, 10, 6);
    CHECK(c.size() == 4 && std::fabs(c[0].e + 5) < 1e-4 && std::fabs(c[2].e - 5) < 1e-4 && std::fabs(c[2].n - 50) < 1e-4, "corridor: two passes, out and back");
    auto bend = pattern::corridor({0, 20, 20}, {0, 0, 20}, 4, 4, 6);
    CHECK(bend.size() == 6 && std::fabs(bend[1].n - 22) < 1e-3 && std::fabs(bend[1].e + 2) < 1e-3, "corridor: keeps its distance round a corner");
    auto r = pattern::circle(5, 5, 10, 7, 8);
    bool round = r.size() == 9;
    for (auto& p : r) round = round && std::fabs(std::hypot(p.n - 5, p.e - 5) - 10) < 1e-3;
    CHECK(round, "circle: closed, every point on the radius");
    auto s = pattern::structure(n, e, 5, 3, 15, 3, 8);
    CHECK(s.size() == 27 && std::fabs(s.front().h - 3) < 1e-4 && std::fabs(s.back().h - 15) < 1e-4, "structure: 3 rings from low to high");
    CHECK(pattern::survey({0, 1}, {0, 1}, 10, 0, 5).empty() && pattern::circle(0, 0, 0, 5, 8).empty(), "not enough to work with: no points");
    SimClock k;
    CHECK(std::fabs(k.take(0.02, false) - 0.02) < 1e-9, "clock: real time");
    k.speed = 4;  CHECK(std::fabs(k.take(1.0, false) - 0.2) < 1e-9, "clock: 4x, and a hiccup is cut short");
    k.paused = true;  CHECK(k.take(0.02, false) == 0, "clock: paused");
    k.step();  CHECK(std::fabs(k.take(0.02, false) - 0.1) < 1e-9 && k.take(0.02, false) == 0, "clock: one step, then still");
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
