// sitl: the simulated drone with NO window, speaking MAVLink over UDP (piece 39).
// The flight code and the simulator run in lockstep, paced to the clock on the wall. A ground station (gcs, or any
// MAVLink one) connects to it. The drone starts on the ground, disarmed, like a real one on a table.
//   ./build/sitl                       run until you press Ctrl-C
//   ./build/sitl --seconds 60          run for a minute and stop
//   ./build/sitl --speed 4             four times faster than real time (for tests)
//   ./build/sitl --perfect             fly with a perfect IMU instead of the noisy one of sim_sensors.cfg
//   ./build/sitl --to 127.0.0.1:14550 --listen 14540
//   ./build/sitl --serial /dev/ttyUSB0 --baud 57600     talk over a serial port instead of UDP (piece 44)
//   ./build/sitl --tcp 5760                             be a TCP server, like ArduPilot's simulator: Mission Planner connects to it (piece 58)
#include <algorithm>
#include <memory>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include "cfg.h"
#include "flight.h"
#include "hal_sim.h"
#include "mav_vehicle.h"
#include "param_table.h"
#include "run_setup.h"
#include "sim_extras.h"
#include "serial_transport.h"
#include "tcp_server_transport.h"
#include "udp_transport.h"

static volatile std::sig_atomic_t g_stop = 0;
static void on_signal(int) { g_stop = 1; }

int main(int argc, char** argv) {
    int tcp_port = 0;  bool perfect = false;  double seconds = 1e18, speed = 1.0;  int listen_port = 14540, to_port = 14550, baud = 57600;  std::string to_host = "127.0.0.1", serial_dev;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--seconds" && i + 1 < argc) seconds = std::atof(argv[++i]);
        else if (a == "--perfect") perfect = true;
        else if (a == "--speed" && i + 1 < argc) speed = std::atof(argv[++i]);
        else if (a == "--listen" && i + 1 < argc) listen_port = std::atoi(argv[++i]);
        else if (a == "--serial" && i + 1 < argc) serial_dev = argv[++i];
        else if (a == "--baud" && i + 1 < argc) baud = std::atoi(argv[++i]);
        else if (a == "--tcp" && i + 1 < argc) tcp_port = std::atoi(argv[++i]);
        else if (a == "--to" && i + 1 < argc) {
            const std::string t = argv[++i];  const auto c = t.find(':');
            to_host = t.substr(0, c);  if (c != std::string::npos) to_port = std::atoi(t.c_str() + c + 1);
        } else { std::fprintf(stderr, "unknown option %s\n", a.c_str());  return 2; }
    }
    std::signal(SIGINT, on_signal);  std::signal(SIGTERM, on_signal);

    const Cfg cfg(CFG_PATH);
    const Cfg sim_cfg(SIM_CFG_PATH);
    const QuadParams qp = QuadParams::from_cfg(cfg);
    RunSetup rs = RunSetup::from_cfgs(cfg, sim_cfg);
    // The IMU is noisy and biased, as sim_sensors.cfg says (--perfect switches that off). Since piece 40 the drone no longer
    // leans over by itself: once the GPS has a fix, its speed and the compass keep the attitude honest. Before the fix
    // (5 s in the simulator) it flies on its gyro alone, which is fine for a few seconds.
    if (perfect) rs.sensors = SensorParams{};
    Params fp;  fp.mag_mount = rs.mag_mount;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;
    fp.start_armed = false;                                           // like a real one: motors off until told
    const int loaded = params_load(fp, FLIGHT_PARAMS_PATH);
    geo::Origin home;  home.lat_deg = sim_cfg.num("gps.origin_lat_deg");  home.lon_deg = sim_cfg.num("gps.origin_lon_deg");
    home.alt_m = sim_cfg.num("gps.origin_alt_m");

    HalSim hal(qp, rs);
    hal.enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);
    hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};      // resting on its feet
    hal.sim().set_motor_speed_to(0);
    Flight flight(fp);
    std::unique_ptr<Transport> wire_owner;
    if (tcp_port > 0) {
        auto t = std::make_unique<TcpServerTransport>(tcp_port);
        if (!t->ok()) return 1;
        wire_owner = std::move(t);
        std::printf("sitl: TCP server on port %d (connect Mission Planner with TCP, host 127.0.0.1), %d saved numbers loaded, %.0fx speed\n", tcp_port, loaded, speed);
    } else if (!serial_dev.empty()) {
        auto s = std::make_unique<SerialTransport>(serial_dev, baud);
        if (!s->ok()) return 1;
        wire_owner = std::move(s);
        std::printf("sitl: serial port %s at %d baud, %d saved numbers loaded, %.0fx speed\n", serial_dev.c_str(), baud, loaded, speed);
    } else {
        auto u = std::make_unique<UdpTransport>(listen_port, to_host, to_port, true);
        if (!u->ok()) { std::fprintf(stderr, "sitl: UDP port %d is already in use: another simulator (or the viewer) is running. Stop it first:  pkill sitl\n", listen_port);  return 1; }
        wire_owner = std::move(u);
        std::printf("sitl: listening on UDP %d, sending to %s:%d, %d saved numbers loaded, %.0fx speed\n",
                    listen_port, to_host.c_str(), to_port, loaded, speed);
    }
    Transport& wire = *wire_owner;
    MavVehicle mav(wire, 1, FLIGHT_PARAMS_PATH);

    using clk = std::chrono::steady_clock;
    const double period = hal.period_us() * 1e-6;
    auto last = clk::now();  double owed = 0, sim_t = 0;
    while (!g_stop && sim_t < seconds) {
        const auto now = clk::now();
        owed += std::min(0.05, std::chrono::duration<double>(now - last).count()) * speed;  last = now;
        while (owed >= period) {
            owed -= period;  sim_t += period;
            flight.set_attitude_target(0, 0, 0, 0);                   // level; the throttle is the height loop's business
            hal.tick();
            flight.step(hal);
            mav.service(flight, hal, extras_from_sim(hal, home, qp));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::printf("sitl: stopped after %.1f s (%ld messages sent, %ld received)\n", sim_t, mav.messages_sent(), mav.messages_received());
    return 0;
}
