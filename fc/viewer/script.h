// script.h: drive the viewer without a person, for tests. VIEWER_SCRIPT=file.txt runs the lines of the file, each on its frame:
//     60  chord ctrl K          press Ctrl+K            120 click 413 384         left click at a point (window pixels)
//     70  text arm              type letters            130 rclick 413 384        right click
//     75  key Enter             press and release       140 drag 300 384 400 384  press, move, release
//     200 log after_arm         print "LOG after_arm <state>" on stdout (the viewer says what its state is)
//     50  page 5                jump to a page (no slide)
//     80  hold 8                wait until the simulation clock says 8 s (slow machines: same result)
//     90  until alarm=1         wait until the state line contains that text (for things whose timing depends on the machine)
//     300 quit                  leave the program
// The events go into Dear ImGui's own input queue (the same one the mouse and keyboard feed), inside this program.
// Nothing is sent to the desktop, so a script cannot press keys or move the pointer in any other window.
// What it cannot do: the flying keys (J, L, Z ...) are read from GLFW directly, not through Dear ImGui.
#pragma once
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <vector>
#include "gui.h"

namespace gui {

struct Script {
    struct Ev { int frame;  std::string what;  std::vector<std::string> a; };
    std::vector<Ev> ev;
    int frame = 0;
    bool quit = false;
    std::function<std::string()> state;
    std::function<double()> sim_time;            // "hold T": the script waits (its frame count stops) until the simulation clock reaches T seconds
    double hold_until = 0;
    std::string until_text;  int until_frames = 0;       // "until TEXT": wait until the state line contains TEXT (gives up after 6000 frames, then the next check fails)
    std::function<void(int)> go_page;           // "page N": jump to page N with no slide

    bool load(const char* path) {
        std::ifstream f(path);
        if (!f) return false;
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::istringstream in(line);
            int fr = 0;  std::string cmd;
            if (!(in >> fr >> cmd)) continue;
            std::vector<std::string> args;  std::string t;
            while (in >> t) args.push_back(t);
            expand(fr, cmd, args);
        }
        return !ev.empty();
    }
    void add(int fr, const std::string& what, std::vector<std::string> a = {}) { ev.push_back({fr, what, std::move(a)}); }
    void expand(int fr, const std::string& cmd, const std::vector<std::string>& a) {
        auto n = [&](size_t i) { return i < a.size() ? a[i] : std::string("0"); };
        if (cmd == "click" || cmd == "rclick") {
            const char* b = cmd == "click" ? "0" : "1";
            add(fr, "move", {n(0), n(1)});  add(fr + 3, "down", {b});  add(fr + 6, "up", {b});
        } else if (cmd == "drag") {
            add(fr, "move", {n(0), n(1)});  add(fr + 3, "down", {"0"});
            const float x0 = (float)std::atof(n(0).c_str()), y0 = (float)std::atof(n(1).c_str()), x1 = (float)std::atof(n(2).c_str()), y1 = (float)std::atof(n(3).c_str());
            for (int i = 1; i <= 8; ++i) add(fr + 3 + i, "move", {std::to_string(x0 + (x1 - x0) * i / 8), std::to_string(y0 + (y1 - y0) * i / 8)});
            add(fr + 14, "up", {"0"});
        } else if (cmd == "chord") {
            add(fr, "keydown", {n(0)});  add(fr + 1, "keydown", {n(1)});  add(fr + 3, "keyup", {n(1)});  add(fr + 4, "keyup", {n(0)});
        } else if (cmd == "key") {
            add(fr, "keydown", {n(0)});  add(fr + 2, "keyup", {n(0)});
        } else if (cmd == "text") {
            std::string s;  for (size_t i = 0; i < a.size(); ++i) s += (i ? " " : "") + a[i];
            add(fr, "text", {s});
        } else add(fr, cmd, a);                                                 // log, quit
    }
    static ImGuiKey key_of(const std::string& k) {
        if (k.size() == 1 && k[0] >= 'A' && k[0] <= 'Z') return (ImGuiKey)(ImGuiKey_A + (k[0] - 'A'));
        if (k == "ctrl") return ImGuiMod_Ctrl;
        if (k == "shift") return ImGuiMod_Shift;
        if (k == "Enter") return ImGuiKey_Enter;
        if (k == "Escape") return ImGuiKey_Escape;
        if (k == "Backspace") return ImGuiKey_Backspace;
        if (k == "Down") return ImGuiKey_DownArrow;
        if (k == "Up") return ImGuiKey_UpArrow;
        return ImGuiKey_None;
    }
    // called once per frame between the backend's NewFrame and ImGui::NewFrame
    float mx = -FLT_MAX, my = -FLT_MAX;                      // where the scripted pointer is (nowhere until the script moves it)
    void step() {
        ImGuiIO& io = ImGui::GetIO();
        bool waiting = hold_until > 0 && sim_time && sim_time() < hold_until;
        if (!waiting) hold_until = 0;
        if (!until_text.empty()) {
            if ((state && state().find(until_text) != std::string::npos) || ++until_frames > 6000) until_text.clear();
            else waiting = true;
        }
        {   // the backend has just queued the REAL pointer position and buttons: drop them, only the script moves the pointer in a test
            ImGuiContext& g = *ImGui::GetCurrentContext();
            for (int i = g.InputEventsQueue.Size - 1; i >= 0; --i) {
                const ImGuiInputEventType t = g.InputEventsQueue[i].Type;
                if (t == ImGuiInputEventType_MousePos || t == ImGuiInputEventType_MouseButton || t == ImGuiInputEventType_MouseWheel) g.InputEventsQueue.erase(g.InputEventsQueue.Data + i);
            }
            io.AddMousePosEvent(mx, my);
        }
        if (waiting) return;                                    // the clock has not got there yet: no events, and the frame count stands still
        for (const Ev& e : ev) {
            if (e.frame != frame) continue;
            if (e.what == "move") { mx = (float)std::atof(e.a[0].c_str());  my = (float)std::atof(e.a[1].c_str());  io.AddMousePosEvent(mx, my); }
            else if (e.what == "down" || e.what == "up") io.AddMouseButtonEvent(std::atoi(e.a[0].c_str()), e.what == "down");
            else if (e.what == "keydown" || e.what == "keyup") { const ImGuiKey k = key_of(e.a[0]);  if (k != ImGuiKey_None) io.AddKeyEvent(k, e.what == "keydown"); }
            else if (e.what == "text") io.AddInputCharactersUTF8(e.a[0].c_str());
            else if (e.what == "log") std::printf("LOG %s %s\n", e.a.empty() ? "" : e.a[0].c_str(), state ? state().c_str() : "");
            else if (e.what == "until" && !e.a.empty()) { until_text.clear();  for (size_t i = 0; i < e.a.size(); ++i) until_text += (i ? " " : "") + e.a[i];  until_frames = 0; }
            else if (e.what == "hold" && !e.a.empty()) hold_until = std::atof(e.a[0].c_str());
            else if (e.what == "page" && go_page && !e.a.empty()) go_page(std::atoi(e.a[0].c_str()));
            else if (e.what == "quit") quit = true;
        }
        std::fflush(stdout);
        ++frame;
    }
};

}  // namespace gui
