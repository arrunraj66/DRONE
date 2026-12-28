// gcs: our own ground station (piece 39, new shell in piece M1). A window that listens to a MAVLink drone (sitl, the viewer, one day the real board),
// shows what it says, and sends it commands. Pages on a side rail: DATA, PLAN, SETUP, CONFIG, LINK. Dear ImGui + ImPlot, the look of the viewer.
//   ./build/gcs                        listens on UDP 14550, talks to 127.0.0.1:14540
//   ./build/gcs --listen 14550 --to 192.168.1.20:14540
#include "mav_inspect.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <memory>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include "gcs_shell.h"
#include "instruments.h"
#include "data_page.h"
#include "config_page.h"
#include "setup_page.h"
#include "mavlink_page.h"
#include "logs_page.h"
#include "plan_page.h"
#include "serial_transport.h"
#include "udp_transport.h"

int main(int argc, char** argv) {
    int listen_port = 14550, to_port = 14540, baud = 57600;  std::string to_host = "127.0.0.1", serial_dev;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--listen" && i + 1 < argc) listen_port = std::atoi(argv[++i]);
        else if (a == "--serial" && i + 1 < argc) serial_dev = argv[++i];      // e.g. /dev/ttyUSB0 (piece 44)
        else if (a == "--baud" && i + 1 < argc) baud = std::atoi(argv[++i]);
        else if (a == "--to" && i + 1 < argc) {
            const std::string t = argv[++i];  const auto c = t.find(':');
            to_host = t.substr(0, c);  if (c != std::string::npos) to_port = std::atoi(t.c_str() + c + 1);
        } else { std::fprintf(stderr, "unknown option %s\n", a.c_str());  return 2; }
    }
    std::unique_ptr<Transport> wire_owner;
    if (!serial_dev.empty()) {
        auto s = std::make_unique<SerialTransport>(serial_dev, baud);
        if (!s->ok()) return 1;                                             // the reason has been printed
        wire_owner = std::move(s);
    } else {
        auto u = std::make_unique<UdpTransport>(listen_port, to_host, to_port);
        if (!u->ok()) { std::fprintf(stderr, "cannot listen on UDP %d (is another ground station running?)\n", listen_port);  return 1; }
        wire_owner = std::move(u);
    }
    Transport& wire = *wire_owner;
    GcsLink link(wire);

    if (!glfwInit()) { std::fprintf(stderr, "cannot start GLFW\n");  return 1; }
    glfwWindowHint(GLFW_SAMPLES, 4);
    int win_w = 1600, win_h = 900;
    if (const GLFWvidmode* vm = glfwGetVideoMode(glfwGetPrimaryMonitor())) { win_w = std::min(win_w, vm->width - 60);  win_h = std::min(win_h, vm->height - 100); }
    GLFWwindow* win = glfwCreateWindow(win_w, win_h, "drone ground station", nullptr, nullptr);
    if (!win) { std::fprintf(stderr, "cannot open window\n");  glfwTerminate();  return 1; }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    gui::init(win);  gui::plots_init();  gui::plots_theme();

    History hist;  double last_hist = 0, params_asked_at = -100;  bool was_ok = false;
    dataui::State data_state;
    cfgui::State config_state;
    setupui::State setup_state;
    mavui::State mav_state;
    logsui::State logs_state;
    planui::State plan_state;
    voice::Speaker speaker;
    std::vector<std::string> shown_log;

    gcsui::Shell shell;
    std::string conn = serial_dev.empty() ? "UDP: listening on port " + std::to_string(listen_port) + ", sending to " + to_host + ":" + std::to_string(to_port)
                                          : "serial: " + serial_dev + " at " + std::to_string(baud) + " baud";
    double prev_time = 0;

    while (!glfwWindowShouldClose(win)) {
        glfwPollEvents();
        const double now = glfwGetTime();
        const float dt = (float)std::min(0.1, now - prev_time);  prev_time = now;
        const uint64_t now_us = (uint64_t)(now * 1e6);
        link.poll(now_us);
        const bool ok = link.link_ok(now_us);
        const VehicleState& s = link.state();
        if (ok && !was_ok) { hist = History();  params_asked_at = -100; }                     // a fresh start of the picture
        was_ok = ok;
        if (ok && now - last_hist > 0.05) { hist.add((float)now, s);  last_hist = now; }
        {   // what is worth saying out loud
            callouts::In in;  in.seen = s.seen;  in.link_ok = ok;  in.armed = s.armed;  in.height_mode = (int)(s.custom_mode & 0xFF);
            in.height_m = s.rel_alt_m;  in.battery_pct = s.remaining_pct;
            in.low_pct = setupui::param_or(link, "BATT_LOW_PCT", 20);  in.crit_pct = setupui::param_or(link, "BATT_CRIT_PCT", 10);
            for (const callouts::Phrase& p : speaker.caller.update(now, in, link.texts(), speaker.opt)) speaker.add(p);
            speaker.pump();
        }
        // ask for the numbers when the link comes up, and again if the list is incomplete a few seconds later
        if (ok && (int)link.params().size() < std::max(1, link.params_expected()) && now - params_asked_at > 4.0) { link.request_params();  params_asked_at = now; }

        int w, h;  glfwGetFramebufferSize(win, &w, &h);
        glViewport(0, 0, w, h);  glClearColor(0.02f, 0.03f, 0.04f, 1);  glClear(GL_COLOR_BUFFER_BIT);
        gui::frame_begin();
        if (ImGui::IsKeyPressed(ImGuiKey_F4, false)) gcsui::rail_open() = !gcsui::rail_open();
        gcsui::background();
        gcsui::StripInfo si;
        si.seen = s.seen;  si.ok = ok;  si.armed = s.armed;  si.prearm = s.prearm_ok;  si.gps = s.gps_ok;  si.sysid = s.sysid;  si.fps = ImGui::GetIO().Framerate;
        si.mode = std::string(GcsLink::mode_name(s.custom_mode)) + ", " + GcsLink::pos_name(s.custom_mode);
        if (s.volts > 0) { char b[64];  std::snprintf(b, sizeof b, "battery %.2f V  %.1f A", s.volts, s.amps);  si.battery = b;  if (s.remaining_pct >= 0) si.battery += "  " + std::to_string(s.remaining_pct) + " %"; }
        else si.battery = "battery: not reported";
        si.wait_text = "waiting for a drone";
        const int clicked = gcsui::rail_and_strip(shell, si, dt);
        if (clicked >= 0) shell.cur = clicked;

        if (shell.cur == 0) dataui::data_page(data_state, link, s, hist, ok, now);

        if (shell.cur == 1) planui::plan_page(plan_state, link, s, hist, ok);

        if (shell.cur == 2) setupui::setup_page(setup_state, link, s, speaker, ok, now);

        if (shell.cur == 3) cfgui::config_page(config_state, link, ok, now, params_asked_at);

        if (shell.cur == 4) mavui::link_page(mav_state, link, s, ok, conn, now_us);
        logsui::tick(logs_state, s, ok, now);                                   // recording goes on whatever page is showing
        if (shell.cur == 5) logsui::logs_page(logs_state, s, ok, now);

        gui::frame_end();
        glfwSwapBuffers(win);
    }
    gui::plots_shutdown();  gui::shutdown();
    glfwDestroyWindow(win);  glfwTerminate();
    return 0;
}
