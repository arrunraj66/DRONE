// hud.h: a fighter-jet style head-up display drawn with Dear ImGui's draw lists over the 3D picture (behind the panels).
// Artificial horizon with a pitch ladder, heading tape, speed tape, height tape, battery bar, corner marks. F2 hides it.
// All numbers come in through Hud (filled by the viewer from the simulator): it never reads anything itself.
#pragma once
#include <cmath>
#include <cstdio>
#include "gui.h"

namespace gui {

struct Hud {
    double roll_rad = 0, pitch_rad = 0, yaw_rad = 0;     // attitude (roll right-side-down positive, pitch nose-up positive, yaw from north)
    double height_m = 0, climb_mps = 0, speed_mps = 0;   // height above ground, climb rate (up positive), ground speed
    double volts = 0, charge_frac = 1;                   // battery
    bool armed = false;
    const char* mode = "";
    float alpha = 1;                                     // 0..1: the page transition fades the whole display
};

inline void hud_draw(const Hud& d, float W, float H) {
    ImDrawList* dl = ImGui::GetBackgroundDrawList();
    const Colours& k = col();
    const float s = fonts().scale;
    auto C = [&](ImVec4 v, float a) { v.w = a * d.alpha;  return ImGui::ColorConvertFloat4ToU32(v); };
    const ImU32 cy = C(k.cyan, 0.95f), cyd = C(k.cyan, 0.40f), cyf = C(k.cyan, 0.12f);
    const float PI = 3.14159265f, R2D = 180.0f / PI;
    ImFont* mono = fonts().mono;
    const float fs = 15.0f * s;
    auto text = [&](float x, float y, ImU32 c, const char* t, bool centre = false, bool right = false) {
        const ImVec2 sz = mono->CalcTextSizeA(fs, 1e9f, 0, t);
        dl->AddText(mono, fs, ImVec2(centre ? x - sz.x / 2 : right ? x - sz.x : x, y - sz.y / 2), c, t);
    };

    // corner marks of the whole picture
    {   const float m = 10 * s, L = 34 * s;
        const ImU32 c = C(k.cyan, 0.55f);
        dl->AddLine(ImVec2(m, m), ImVec2(m + L, m), c, 2);          dl->AddLine(ImVec2(m, m), ImVec2(m, m + L), c, 2);
        dl->AddLine(ImVec2(W - m, m), ImVec2(W - m - L, m), c, 2);  dl->AddLine(ImVec2(W - m, m), ImVec2(W - m, m + L), c, 2);
        dl->AddLine(ImVec2(m, H - m), ImVec2(m + L, H - m), c, 2);  dl->AddLine(ImVec2(m, H - m), ImVec2(m, H - m - L), c, 2);
        dl->AddLine(ImVec2(W - m, H - m), ImVec2(W - m - L, H - m), c, 2);  dl->AddLine(ImVec2(W - m, H - m), ImVec2(W - m, H - m - L), c, 2);
    }

    const float cx = W * 0.5f, cyy = H * 0.52f;

    // artificial horizon: a pitch ladder that turns with the roll. 5 pixels per degree.
    {   const float K = 5.0f * s, half = 52 * s;
        const float r = (float)d.roll_rad, pit = (float)(d.pitch_rad * R2D);
        const ImVec2 dir(std::cos(r), -std::sin(r)), up(-std::sin(r), -std::cos(r));
        dl->PushClipRect(ImVec2(cx - 150 * s, cyy - 110 * s), ImVec2(cx + 150 * s, cyy + 110 * s), true);
        for (int a = -40; a <= 40; a += 5) {
            const float off = (a - pit) * K;
            if (std::fabs(off) > 120 * s) continue;
            const ImVec2 c(cx + up.x * off, cyy + up.y * off);
            const bool horizon = a == 0, big = a % 10 == 0;
            const float hl = horizon ? 120 * s : big ? half : half * 0.5f;
            const ImU32 col = horizon ? cy : C(k.cyan, big ? 0.75f : 0.40f);
            if (horizon) {                                                  // the horizon: a line with a gap in the middle
                const float gap = 22 * s;
                dl->AddLine(ImVec2(c.x - dir.x * hl, c.y - dir.y * hl), ImVec2(c.x - dir.x * gap, c.y - dir.y * gap), col, 2);
                dl->AddLine(ImVec2(c.x + dir.x * gap, c.y + dir.y * gap), ImVec2(c.x + dir.x * hl, c.y + dir.y * hl), col, 2);
            } else {
                const float gap = big ? 18 * s : 14 * s, tick = 6 * s * (a > 0 ? 1 : -1) * -1;   // the end ticks point toward the horizon
                const ImVec2 l0(c.x - dir.x * hl, c.y - dir.y * hl), l1(c.x - dir.x * gap, c.y - dir.y * gap);
                const ImVec2 r0(c.x + dir.x * gap, c.y + dir.y * gap), r1(c.x + dir.x * hl, c.y + dir.y * hl);
                dl->AddLine(l0, l1, col, 1.5f);  dl->AddLine(r0, r1, col, 1.5f);
                dl->AddLine(l0, ImVec2(l0.x + up.x * tick, l0.y + up.y * tick), col, 1.5f);
                dl->AddLine(r1, ImVec2(r1.x + up.x * tick, r1.y + up.y * tick), col, 1.5f);
                if (big) {
                    char b[8];  std::snprintf(b, sizeof b, "%d", std::abs(a));
                    text(l0.x - 16 * s, l0.y, cyd, b, true);  text(r1.x + 16 * s, r1.y, cyd, b, true);
                }
            }
        }
        dl->PopClipRect();
        // the aircraft symbol (fixed): a small W with a dot
        dl->AddLine(ImVec2(cx - 46 * s, cyy), ImVec2(cx - 14 * s, cyy), C(k.amber, 1), 3);
        dl->AddLine(ImVec2(cx - 14 * s, cyy), ImVec2(cx - 14 * s, cyy + 9 * s), C(k.amber, 1), 3);
        dl->AddLine(ImVec2(cx + 46 * s, cyy), ImVec2(cx + 14 * s, cyy), C(k.amber, 1), 3);
        dl->AddLine(ImVec2(cx + 14 * s, cyy), ImVec2(cx + 14 * s, cyy + 9 * s), C(k.amber, 1), 3);
        dl->AddCircleFilled(ImVec2(cx, cyy), 2.5f * s, C(k.amber, 1));
        // the roll arc above: ticks every 10 degrees to 60, a pointer that follows the roll
        const float RR = 128 * s;
        const ImVec2 o(cx, cyy);
        dl->PathArcTo(o, RR, -PI / 2 - 60.0f / R2D, -PI / 2 + 60.0f / R2D, 48);  dl->PathStroke(cyd, 0, 1.5f);
        for (int a = -60; a <= 60; a += 10) {
            const float t = -PI / 2 + a / R2D, l = (a % 30 == 0) ? 10 * s : 6 * s;
            dl->AddLine(ImVec2(o.x + std::cos(t) * RR, o.y + std::sin(t) * RR), ImVec2(o.x + std::cos(t) * (RR - l), o.y + std::sin(t) * (RR - l)), cyd, 1.5f);
        }
        const float t = -PI / 2 - r;                                         // the sky pointer: turns the opposite way to the drone
        dl->AddTriangleFilled(ImVec2(o.x + std::cos(t) * (RR - 2 * s), o.y + std::sin(t) * (RR - 2 * s)),
                              ImVec2(o.x + std::cos(t + 0.05f) * (RR - 14 * s), o.y + std::sin(t + 0.05f) * (RR - 14 * s)),
                              ImVec2(o.x + std::cos(t - 0.05f) * (RR - 14 * s), o.y + std::sin(t - 0.05f) * (RR - 14 * s)), cy);
    }

    // heading tape at the bottom
    {   const float y0 = H - 64 * s, w = 150 * s, per_deg = 4.0f * s;
        float yaw = (float)(d.yaw_rad * R2D);  yaw = std::fmod(yaw + 360.0f, 360.0f);
        dl->AddRectFilled(ImVec2(cx - w, y0 - 12 * s), ImVec2(cx + w, y0 + 14 * s), cyf);
        dl->PushClipRect(ImVec2(cx - w, y0 - 14 * s), ImVec2(cx + w, y0 + 40 * s), true);
        for (int a = (int)yaw - 45; a <= (int)yaw + 45; ++a) {
            if (a % 5) continue;
            const float x = cx + (a - yaw) * per_deg;
            const int n = ((a % 360) + 360) % 360;
            const bool ten = n % 10 == 0;
            dl->AddLine(ImVec2(x, y0 + 14 * s), ImVec2(x, y0 + (ten ? 4 : 8) * s), cyd, 1.5f);
            if (n % 45 == 0) {
                static const char* N[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
                text(x, y0 - 2 * s, cy, N[n / 45], true);
            } else if (ten) { char b[8];  std::snprintf(b, sizeof b, "%d", n);  text(x, y0 + 26 * s, cyd, b, true); }
        }
        dl->PopClipRect();
        dl->AddTriangleFilled(ImVec2(cx, y0 - 16 * s), ImVec2(cx - 6 * s, y0 - 26 * s), ImVec2(cx + 6 * s, y0 - 26 * s), C(k.amber, 1));
        char b[16];  std::snprintf(b, sizeof b, "%03.0f", yaw);
        text(cx, y0 - 38 * s, C(k.amber, 1), b, true);
    }

    // two vertical tapes: speed on the left, height on the right
    auto tape = [&](float x, bool left, double value, double span, double step, double label_step, const char* title, const char* unit, ImU32 accent) {
        const float h = 150 * s, w = 62 * s, per = h / (float)span;
        const float x0 = left ? x - w : x, x1 = left ? x : x + w;
        dl->AddRectFilled(ImVec2(x0, cyy - h), ImVec2(x1, cyy + h), cyf);
        dl->AddLine(ImVec2(left ? x1 : x0, cyy - h), ImVec2(left ? x1 : x0, cyy + h), cyd, 1.5f);
        dl->PushClipRect(ImVec2(x0 - 2, cyy - h), ImVec2(x1 + 2, cyy + h), true);
        const double lo = value - span, hi = value + span;
        for (double v = std::floor(lo / step) * step; v <= hi; v += step) {
            const float y = cyy - (float)(v - value) * per;
            const long n = std::lround(v / step), every = std::max(1L, std::lround(label_step / step));
            const bool big = n % every == 0;
            const float tl = (big ? 12 : 6) * s;
            dl->AddLine(ImVec2(left ? x1 : x0, y), ImVec2(left ? x1 - tl : x0 + tl, y), cyd, 1.5f);
            if (big) { char b[16];  std::snprintf(b, sizeof b, "%.0f", v);  text(left ? x1 - 18 * s : x0 + 18 * s, y, cyd, b, true); }
        }
        dl->PopClipRect();
        const float bw = 56 * s, bh = 22 * s;                                        // the readout box in the middle
        const float bx0 = left ? x1 - bw - 6 * s : x0 + 6 * s;
        dl->AddRectFilled(ImVec2(bx0, cyy - bh / 2), ImVec2(bx0 + bw, cyy + bh / 2), C(k.cyan, 0.18f));
        dl->AddRect(ImVec2(bx0, cyy - bh / 2), ImVec2(bx0 + bw, cyy + bh / 2), accent, 0, 0, 1.5f);
        char b[24];  std::snprintf(b, sizeof b, "%.1f", value);
        text(bx0 + bw / 2, cyy, accent, b, true);
        text((x0 + x1) / 2, cyy - h - 12 * s, cyd, title, true);
        text((x0 + x1) / 2, cyy + h + 12 * s, cyd, unit, true);
    };
    tape(cx - 175 * s, true, d.speed_mps, 6.0, 0.5, 1.0, "SPEED", "M/S", cy);
    const bool low = d.height_m < 0.6;
    tape(cx + 175 * s, false, d.height_m, 6.0, 0.5, 1.0, "HEIGHT", "M", low ? C(k.amber, 1) : cy);
    {   char b[24];  std::snprintf(b, sizeof b, "%+.1f M/S", d.climb_mps);                 // climb rate under the height tape
        text(cx + 175 * s + 31 * s, cyy + 150 * s + 30 * s, d.climb_mps < -2.0 ? C(k.red, 1) : cyd, b, true); }

    // battery bar and mode, below the middle of the picture (clear of the panels)
    {   const float bw = 140 * s, bh = 8 * s, bx = cx - bw / 2, by = H - 150 * s;
        const bool none = d.volts < 0.1;                                              // vehicle.cfg has battery.cells = 0: an ideal supply
        const float f = none ? 1.0f : (float)std::max(0.0, std::min(1.0, d.charge_frac));
        const ImVec4 c = none ? k.cyan_dim : f > 0.4f ? k.cyan : f > 0.2f ? k.amber : k.red;
        dl->AddRect(ImVec2(bx, by), ImVec2(bx + bw, by + bh), C(c, 0.8f));
        dl->AddRectFilled(ImVec2(bx + 2, by + 2), ImVec2(bx + 2 + (bw - 4) * f, by + bh - 2), C(c, 0.7f));
        char b[40];
        if (none) std::snprintf(b, sizeof b, "BATTERY  IDEAL SUPPLY");
        else std::snprintf(b, sizeof b, "BAT %3.0f%%   %4.1f V", f * 100, d.volts);
        text(cx, by - 12 * s, C(c, 1), b, true);
        char m[48];  std::snprintf(m, sizeof m, "%s   %s", d.armed ? "ARMED" : "DISARMED", d.mode);
        text(cx, by + 22 * s, d.armed ? C(k.green, 1) : C(k.cyan, 0.5f), m, true);
    }
}

}  // namespace gui
