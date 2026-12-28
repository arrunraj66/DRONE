// rail.h: the side rail (the pages on the left, they fold to icons), the slim status strip across the top, and the "coming soon" pages.
//   click a page, press F5..F8, Tab / Shift+Tab, "," and "." to move; F4 or the arrow at the foot folds the rail.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "pages.h"

namespace gui {

inline bool& rail_open() { static bool v = true;  return v; }

// a small picture for each page, drawn with lines so no icon font is needed
inline void rail_icon(ImDrawList* dl, int page, ImVec2 c, float r, ImU32 k) {
    const float t = 1.6f * fonts().scale;
    switch (page) {
    case 0:                                                     // FLIGHT: a quadcopter from above
        dl->AddLine(ImVec2(c.x - r, c.y - r), ImVec2(c.x + r, c.y + r), k, t);
        dl->AddLine(ImVec2(c.x - r, c.y + r), ImVec2(c.x + r, c.y - r), k, t);
        for (int i = 0; i < 4; ++i) dl->AddCircle(ImVec2(c.x + ((i & 1) ? r : -r), c.y + ((i & 2) ? r : -r)), r * 0.4f, k, 12, t);
        break;
    case 1:                                                     // VEHICLE: a hexagon (a part) with a hub
        dl->AddNgon(c, r * 1.15f, k, 6, t);
        dl->AddCircleFilled(c, r * 0.3f, k, 10);
        break;
    case 2: {                                                   // SENSORS: a wave
        ImVec2 p[14];
        for (int i = 0; i < 14; ++i) { const float u = i / 13.0f;  p[i] = ImVec2(c.x - r * 1.1f + 2.2f * r * u, c.y - r * 0.75f * std::sin(u * 7.85f)); }
        dl->AddPolyline(p, 14, k, 0, t);
        break; }
    case 3: {                                                   // HELP: a question mark
        const ImVec2 sz = fonts().title->CalcTextSizeA(r * 2.4f, 1e9f, 0, "?");
        dl->AddText(fonts().title, r * 2.4f, ImVec2(c.x - sz.x * 0.5f, c.y - sz.y * 0.5f), k, "?");
        break; }
    case 4:                                                     // WORLD: a globe
        dl->AddCircle(c, r * 1.1f, k, 24, t);
        dl->AddEllipse(c, ImVec2(r * 0.5f, r * 1.1f), k, 0, 20, t);
        dl->AddLine(ImVec2(c.x - r * 1.1f, c.y), ImVec2(c.x + r * 1.1f, c.y), k, t);
        break;
    case 5: {                                                   // PID: three sliders
        const float knob[3] = {0.45f, -0.35f, 0.15f};
        for (int i = 0; i < 3; ++i) {
            const float x = c.x + (i - 1) * r * 0.95f;
            dl->AddLine(ImVec2(x, c.y - r), ImVec2(x, c.y + r), k, t);
            dl->AddRectFilled(ImVec2(x - r * 0.3f, c.y + knob[i] * r - r * 0.18f), ImVec2(x + r * 0.3f, c.y + knob[i] * r + r * 0.18f), k);
        }
        break; }
    case 6: {                                                   // KALMAN: a bell curve (a belief)
        ImVec2 p[16];
        for (int i = 0; i < 16; ++i) { const float u = (i - 7.5f) / 4.0f;  p[i] = ImVec2(c.x + (i - 7.5f) * r * 0.15f * 1.5f, c.y + r * 0.9f - 1.8f * r * std::exp(-u * u * 0.5f)); }
        dl->AddPolyline(p, 16, k, 0, t);
        dl->AddLine(ImVec2(c.x - r * 1.1f, c.y + r * 0.9f), ImVec2(c.x + r * 1.1f, c.y + r * 0.9f), k, t);
        break; }
    default:                                                    // HITL: a computer and a board, linked
        dl->AddRect(ImVec2(c.x - r * 1.2f, c.y - r * 0.6f), ImVec2(c.x - r * 0.3f, c.y + r * 0.6f), k, 0, 0, t);
        dl->AddRect(ImVec2(c.x + r * 0.3f, c.y - r * 0.6f), ImVec2(c.x + r * 1.2f, c.y + r * 0.6f), k, 0, 0, t);
        dl->AddLine(ImVec2(c.x - r * 0.3f, c.y), ImVec2(c.x + r * 0.3f, c.y), k, t);
        break;
    }
}

inline const char* page_blurb(int p) {
    static const char* b[N_PAGES] = {"pilot panel and head-up display", "the drone: numbers, look, weather", "live graphs and sensor knobs", "every key",
                                     "environment and world editor", "the control loops, live", "the estimator, step by step", "the real board in the loop"};
    return b[p];
}

// The rail and the strip. Returns the page that was clicked (or -1). Call it every frame before pager.draw().
inline int rail_bar(Pager& pg, float W, float dt, double sim_time, float fps, bool armed) {
    const float s = fonts().scale;
    const ImVec2 DS = ImGui::GetIO().DisplaySize;
    const float full = 190 * s, slim = 62 * s, target = rail_open() ? full : slim;
    float& rw = rail_w();
    if (rw <= 0) rw = target;
    rw += (target - rw) * (1 - std::exp(-dt * 14.0f));                      // folds and unfolds smoothly
    const float open_f = std::min(1.0f, std::max(0.0f, (rw - slim) / (full - slim)));
    const Colours& k = col();
    auto U = [&](ImVec4 v, float a) { v.w = a;  return ImGui::ColorConvertFloat4ToU32(v); };
    const ImGuiWindowFlags fl = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoMove |
                                ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollWithMouse;
    int clicked = -1;

    // ---- the rail
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(rw, DS.y));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0);
    ImGui::Begin("##rail", nullptr, fl);
    ImGui::PopStyleVar(2);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilledMultiColor(ImVec2(0, 0), ImVec2(rw, DS.y), U(ImVec4(0.01f, 0.03f, 0.05f, 1), 0.90f), U(ImVec4(0.01f, 0.03f, 0.05f, 1), 0.70f),
                                U(ImVec4(0.01f, 0.03f, 0.05f, 1), 0.70f), U(ImVec4(0.01f, 0.03f, 0.05f, 1), 0.90f));
    dl->AddLine(ImVec2(rw, 0), ImVec2(rw, DS.y), U(k.cyan, 0.32f), 1);
    {   const float fs = 17 * s;                                            // the name of the program
        dl->AddText(fonts().title, fs, ImVec2(open_f > 0.5f ? 20 * s : 12 * s, 16 * s), U(k.cyan, 1), open_f > 0.5f ? "DRONE//CUBE" : "D//C");
        if (open_f > 0.05f) dl->AddText(fonts().mono, 13 * s, ImVec2(20 * s, 16 * s + fs + 2 * s), U(k.cyan_dim, open_f), "SIMULATION");
    }
    const float y0 = 84 * s, ih = 50 * s;
    if (pg.underline_x < 0) pg.underline_x = y0 + rail_pos(pg.cur) * ih;     // the bright marker chases the active page (reusing the old field)
    pg.underline_x += (y0 + rail_pos(pg.cur) * ih - pg.underline_x) * (1 - std::exp(-dt * 16.0f));
    dl->AddRectFilled(ImVec2(0, pg.underline_x + 6 * s), ImVec2(rw, pg.underline_x + ih - 6 * s), U(k.cyan, 0.10f));
    dl->AddRectFilled(ImVec2(0, pg.underline_x + 6 * s), ImVec2(3 * s, pg.underline_x + ih - 6 * s), U(k.cyan, 1));
    for (int i = 0; i < N_PAGES; ++i) {
        const int p = RAIL_ORDER[i];
        const bool on = p == pg.cur, soon = p > 7;
        ImGui::SetCursorScreenPos(ImVec2(0, y0 + i * ih));
        ImGui::PushID(p);
        if (ImGui::InvisibleButton("item", ImVec2(rw, ih))) clicked = p;
        const bool hot = ImGui::IsItemHovered();
        ImGui::PopID();
        if (hot && open_f < 0.5f) ImGui::SetTooltip("%s%s", page_name(p), soon ? "  (coming soon)" : "");
        if (hot && !on) dl->AddRectFilled(ImVec2(0, y0 + i * ih + 6 * s), ImVec2(rw, y0 + (i + 1) * ih - 6 * s), U(k.cyan, 0.06f));
        const float cy = y0 + (i + 0.5f) * ih;
        const ImU32 ic = on ? U(k.cyan, 1) : hot ? U(k.text, 0.95f) : U(k.cyan_dim, soon ? 0.65f : 1.0f);
        rail_icon(dl, p, ImVec2(31 * s, cy), 9 * s, ic);
        if (open_f > 0.05f) {
            const ImVec2 sz = fonts().title->CalcTextSizeA(15 * s, 1e9f, 0, page_name(p));
            dl->AddText(fonts().title, 15 * s, ImVec2(62 * s, cy - sz.y * 0.5f - (soon ? 5 * s : 0)), on ? U(k.cyan, open_f) : hot ? U(k.text, open_f) : U(k.cyan_dim, open_f * (soon ? 0.7f : 1.0f)), page_name(p));
            if (soon) dl->AddText(fonts().mono, 11 * s, ImVec2(62 * s, cy + 6 * s), U(k.amber, open_f * 0.8f), "COMING SOON");
        }
    }
    {   const float fy = DS.y - 46 * s;                                     // the fold button
        ImGui::SetCursorScreenPos(ImVec2(0, fy));
        if (ImGui::InvisibleButton("fold", ImVec2(rw, 46 * s))) rail_open() = !rail_open();
        if (ImGui::IsItemHovered()) dl->AddRectFilled(ImVec2(0, fy), ImVec2(rw, DS.y), U(k.cyan, 0.06f));
        const float d = rail_open() ? -1.0f : 1.0f, cx = 31 * s, cy = fy + 23 * s;
        dl->AddTriangleFilled(ImVec2(cx + d * 6 * s, cy), ImVec2(cx - d * 4 * s, cy - 7 * s), ImVec2(cx - d * 4 * s, cy + 7 * s), U(k.cyan_dim, 1));
        if (open_f > 0.05f) dl->AddText(fonts().mono, 12 * s, ImVec2(62 * s, cy - 7 * s), U(k.cyan_dim, open_f), "FOLD  (F4)");
    }
    ImGui::End();

    // ---- the strip across the top: which page, the state lights, the clock and the frame rate. Solid enough to read over any scene.
    const float SH = 46 * s;
    ImGui::SetNextWindowPos(ImVec2(rw, 0));
    ImGui::SetNextWindowSize(ImVec2(std::max(1.0f, W - rw), SH));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0);
    ImGui::Begin("##strip", nullptr, fl | ImGuiWindowFlags_NoInputs);
    ImGui::PopStyleVar(2);
    dl = ImGui::GetWindowDrawList();
    const ImVec4 ink(0.008f, 0.020f, 0.032f, 1);
    dl->AddRectFilledMultiColor(ImVec2(rw, 0), ImVec2(W, SH), U(ink, 0.95f), U(ink, 0.95f), U(ink, 0.88f), U(ink, 0.88f));
    dl->AddLine(ImVec2(rw, SH), ImVec2(W, SH), U(k.cyan, 0.42f), 1);
    dl->AddRectFilled(ImVec2(rw, SH - 1 * s), ImVec2(rw + 140 * s, SH + 1 * s), U(k.cyan, 1));      // a bright tab at the start of the line
    const double tnow = ImGui::GetTime();
    {   const float fs = 20 * s, x = rw + 22 * s;
        dl->AddText(fonts().title, fs, ImVec2(x, 5 * s), U(k.cyan, 1), page_name(pg.cur));
        dl->AddText(fonts().mono, 13 * s, ImVec2(x, 5 * s + fs + 1 * s), U(k.cyan_dim, 1.0f), page_blurb(pg.cur));
        // right side, from the right edge inwards: the clock, then a row of state lights under it
        const std::string clk = clock_text(sim_time);
        const ImVec2 sz = fonts().mono->CalcTextSizeA(17 * s, 1e9f, 0, clk.c_str());
        dl->AddText(fonts().mono, 17 * s, ImVec2(W - 22 * s - sz.x, 4 * s), U(k.text, 1), clk.c_str());
        const Status& st = status();
        struct Chip { const char* text;  ImVec4 c;  bool pulse; };
        char run[32];
        if (st.paused) std::snprintf(run, sizeof run, "PAUSED");
        else if (std::fabs(st.speed - 1.0f) < 0.02f) std::snprintf(run, sizeof run, "RUN");
        else std::snprintf(run, sizeof run, "RUN %.2gx", st.speed);
        char fp[24];  std::snprintf(fp, sizeof fp, "%.0f FPS", fps);
        const Chip chips[4] = {{run, st.paused ? k.amber : k.green, st.paused}, {st.board ? "BOARD" : "SIM", st.board ? k.amber : k.cyan, false},
                               {armed ? "ARMED" : "SAFE", armed ? k.red : k.cyan_dim, armed}, {fp, fps < 30 ? k.amber : k.cyan_dim, false}};
        float x2 = W - 22 * s;
        const float cy2 = 4 * s + 17 * s + 9 * s;
        for (int i = 3; i >= 0; --i) {
            const ImVec2 tsz = fonts().mono->CalcTextSizeA(13 * s, 1e9f, 0, chips[i].text);
            x2 -= tsz.x;
            dl->AddText(fonts().mono, 13 * s, ImVec2(x2, cy2 - tsz.y * 0.5f), U(chips[i].c, 1), chips[i].text);
            if (i < 3) {                                                          // the light (the last chip, the frame rate, has none)
                const float pulse = chips[i].pulse && settings().motion ? 0.55f + 0.45f * std::sin((float)tnow * 6.0f) : 1.0f;
                x2 -= 12 * s;
                dl->AddCircleFilled(ImVec2(x2 + 3 * s, cy2), 6 * s, U(chips[i].c, 0.16f * pulse));
                dl->AddCircleFilled(ImVec2(x2 + 3 * s, cy2), 3 * s, U(chips[i].c, pulse));
            }
            x2 -= 16 * s;
        }
    }
    ImGui::End();
    return clicked;
}

// The pages that are planned but not built yet: one panel that says what will be on the page.
inline void coming_page(int page, float W) {
    struct Info { const char* batch;  const char* what;  const char* line[4]; };
    static const Info info[4] = {
        {"C", "Place the world with the mouse: click the ground and drop a building, a tree, a pad, a wind column or a no-fly circle, then drag it.",
         {"environment: time of day, fog, rain, wind", "world editor with mouse placement", "movable objects and the rover", "save and load the world file"}},
        {"D", "The control loops, live: every PID loop of the drone with its target, its real value and its output drawn as it flies.",
         {"rate loops (roll, pitch, yaw), then angle and height", "sliders for P, I and D that act while it flies", "a step-response button and a picture of the loop", "the D term and its filter, explained with the graphs"}},
        {"D", "The estimator, step by step: first one number (height) with a barometer, then the three-number height filter, then the full one.",
         {"the guess, the measurement and the gain, on a graph", "how the uncertainty grows and shrinks", "noise sliders you can change while it runs", "needs the Kalman code lesson first"}},
        {"D", "The real board in the loop: this viewer shows what the board does while the board flies the simulated drone.",
         {"link status, lost packets and step time", "sensor data going to the board, motor numbers coming back", "the same graphs as the simulation, side by side", "needs the HITL link code first"}},
    };
    const Info& in = info[std::max(0, std::min(3, page - 4))];
    char title[64];
    std::snprintf(title, sizeof title, "%s   COMING IN BATCH %s", page_name(page), in.batch);
    if (!panel_begin("COMING", ImVec2(W * 0.5f, top_margin() + 24 * fonts().scale), ImVec2(0.5f, 0), 620)) { ImGui::End();  return; }
    heading(title);
    ImGui::Separator();
    ImGui::TextWrapped("%s", in.what);
    ImGui::Spacing();
    for (const char* l : in.line) {
        ImGui::TextColored(col().amber, "+");
        ImGui::SameLine();
        ImGui::TextWrapped("%s", l);
    }
    ImGui::Spacing();
    ImGui::TextDisabled("Nothing on this page works yet. The pages that do are FLIGHT, VEHICLE, WORLD, SENSORS, PID and HELP.");
    ImGui::End();
}

}  // namespace gui
