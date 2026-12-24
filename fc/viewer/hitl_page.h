// hitl_page.h: the HITL page of the viewer. While connected, the BOARD's motor numbers drive the drone.
#pragma once
#include "hitl_host.h"
#include "neon.h"

namespace gui {
struct HitlUi {
    HitlHost host;
    char port[64] = "/dev/ttyACM0";
    float board[4] = {0, 0, 0, 0}, pc[4] = {0, 0, 0, 0};
    bool was_on = false;

    // call right after flight->step(*hal)
    void tick(HalSim& hal, Flight& f, double throttle, double roll, double pitch, double yaw) {
        if (host.connected() && host.step(hal, f, throttle, roll, pitch, yaw)) for (int i = 0; i < 4; ++i) board[i] = host.act.motor[i];
        if (was_on && !host.connected()) f.disarm();      // link gone: motors off, never a silent take-over
        was_on = host.connected();
    }
    void panel(const Params& p, float W) {
        if (panel_begin("HITL: BOARD IN THE LOOP", ImVec2(W * 0.5f, top_margin() + 24 * fonts().scale), ImVec2(0.5f, 0), 560)) {
            ImGui::InputText("serial port", port, sizeof port);
            if (!host.connected()) {
                if (ImGui::Button("Connect", ImVec2(-FLT_MIN, 0))) { std::string s = port;  s.erase(0, s.find_first_not_of(" \t"));  s.erase(s.find_last_not_of(" \t") + 1);  host.connect(s, p); }
                if (!host.error.empty()) ImGui::TextWrapped("%s", host.error.c_str());
                ImGui::TextWrapped("Not connected: the PC is flying. Nucleo: /dev/ttyACM0. No hardware: run ./build/hitl_fake_board and type the port it prints.");
            } else {
                if (ImGui::Button("Disconnect", ImVec2(-FLT_MIN, 0))) host.disconnect();
                ImGui::Text("CONNECTED: the board is flying the drone");
                ImGui::Text("round trip %.2f ms (under 2.5 ms = real time)", host.round_ms);
                ImGui::Text("board step %u cycles, bad frames %u", host.act.cycles, host.act.bad);
                ImGui::Text("board: %s, height %.2f m", host.act.armed ? (host.act.waiting ? "armed, idle" : "ARMED") : "disarmed", host.act.height);
                ImGui::Text("roll %.1f  pitch %.1f  yaw %.1f deg", host.act.roll * 57.3f, host.act.pitch * 57.3f, host.act.yaw * 57.3f);
                for (int i = 0; i < 4; ++i) { char t[32];  std::snprintf(t, sizeof t, "motor %d: %.3f", i + 1, board[i]);  ImGui::ProgressBar(board[i], ImVec2(-FLT_MIN, 0), t); }
                ImGui::TextWrapped("Arm and take off on the FLIGHT page as usual (Z, Z).");
            }
        }
        ImGui::End();
    }
};
}  // namespace gui
