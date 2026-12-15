// test_serial: the drone and the ground station talk MAVLink over a serial port (piece 44).
// There is no cable here, so the "port" is a pseudo-terminal pair from the operating system: two ends of a
// pretend serial line. The drone opens one end exactly as it would open /dev/ttyUSB0; the ground station gets the other.
#include <fcntl.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "cfg.h"
#include "flight.h"
#include "hal_sim.h"
#include "mav_gcs.h"
#include "mav_vehicle.h"
#include "param_table.h"
#include "run_setup.h"
#include "serial_transport.h"
#include "sim_extras.h"

// counts the bytes that go through, so the test can say how busy the line is
struct Counting : Transport {
    Transport& in;  size_t sent = 0;
    explicit Counting(Transport& t) : in(t) {}
    void send(const uint8_t* d, size_t n) override { sent += n;  in.send(d, n); }
    size_t recv(uint8_t* b, size_t cap) override { return in.recv(b, cap); }
};

struct Pty {
    int master = -1;  std::string slave;
    Pty() {
        master = ::posix_openpt(O_RDWR | O_NOCTTY);
        if (master < 0 || ::grantpt(master) < 0 || ::unlockpt(master) < 0) { master = -1;  return; }
        slave = ::ptsname(master);
        termios t{};  ::tcgetattr(master, &t);  ::cfmakeraw(&t);  ::tcsetattr(master, TCSANOW, &t);
    }
};

int main() {
    std::puts("MAVLink over a serial port");
    Pty pty;
    CHECK(pty.master >= 0, "a pretend serial line was made");
    if (pty.master < 0) return 1;
    std::printf("        (the drone's end: %s)\n", pty.slave.c_str());

    SerialTransport bad("/dev/does_not_exist", 57600);
    CHECK(!bad.ok(), "a port that does not exist: refused, no crash");
    SerialTransport badbaud(pty.slave, 12345);
    CHECK(!badbaud.ok(), "a baud rate that is not a real one: refused");

    SerialTransport drone_end(pty.slave, 57600);
    CHECK(drone_end.ok(), "the drone's end opens like a real port");
    SerialTransport gcs_end(pty.master);
    Counting counted(drone_end);

    // raw bytes, both ways, including values a text terminal would change (0x0A, 0x0D, 0x03, 0x1A, 0xFF, 0x00)
    {
        uint8_t msg[8] = {0xFD, 0x0A, 0x0D, 0x03, 0x1A, 0xFF, 0x00, 0x7F}, got[16] = {};
        drone_end.send(msg, 8);
        usleep(20000);
        const size_t n = gcs_end.recv(got, sizeof got);
        CHECK(n == 8 && std::memcmp(got, msg, 8) == 0, "drone to ground: 8 awkward bytes arrive unchanged");
        gcs_end.send(msg, 8);
        usleep(20000);
        const size_t m = drone_end.recv(got, sizeof got);
        CHECK(m == 8 && std::memcmp(got, msg, 8) == 0, "ground to drone: the same");
    }

    // a whole flight over it
    const Cfg cfg(CFG_PATH), sim_cfg(SIM_CFG_PATH);
    QuadParams qp = QuadParams::from_cfg(cfg);  RunSetup rs = RunSetup::from_cfgs(cfg, sim_cfg);
    geo::Origin home;  home.lat_deg = sim_cfg.num("gps.origin_lat_deg");  home.lon_deg = sim_cfg.num("gps.origin_lon_deg");  home.alt_m = sim_cfg.num("gps.origin_alt_m");
    HalSim hal(qp, rs);
    Params fp;  fp.mag_mount = rs.mag_mount;  fp.hover_throttle = hover_throttle(cfg, 2.0);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;  fp.start_armed = false;
    Flight flight(fp);
    hal.enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);
    hal.sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
    hal.sim().set_motor_speed_to(0);
    MavVehicle veh(counted, 1, "");
    GcsLink gcs(gcs_end);
    auto run = [&](double seconds) {
        for (int k = 0, n = (int)(seconds * 400); k < n; ++k) {
            flight.set_attitude_target(0, 0, 0, 0);  hal.tick();  flight.step(hal);
            veh.service(flight, hal, extras_from_sim(hal, home, qp));
            gcs.poll(hal.now_us());
            if (k % 40 == 0) usleep(200);                 // let the operating system move the bytes along
        }
    };
    // a little noise on the line first (a radio picks up junk): the ground station must shrug it off
    { uint8_t junk[40];  for (int i = 0; i < 40; ++i) junk[i] = (uint8_t)(i * 37 + 11);  drone_end.send(junk, 40);  gcs_end.send(junk, 40); }
    run(2.0);
    const size_t before = counted.sent;
    run(10.0);
    const double per_s = (counted.sent - before) / 10.0;
    std::printf("        (the drone sends %.0f bytes a second; a 57600 baud line carries about 5760)\n", per_s);
    CHECK(gcs.state().seen && gcs.state().n_heartbeat >= 8, "the ground station sees the drone's heartbeat over the serial line");
    CHECK(per_s < 0.4 * 5760, "and the telemetry fits a 57600 baud line with room to spare (under 40 %)");
    CHECK(drone_end.dropped() == 0, "nothing had to be thrown away");

    gcs.request_params();  run(3.0);
    int n_par = 0;  param_table(n_par);
    std::printf("        (%d of %d parameters received)\n", (int)gcs.params().size(), n_par);
    CHECK((int)gcs.params().size() == n_par, "the whole parameter list comes across");

    run(10.0);                                              // the GPS fix and the barometer settle
    gcs.arm();  run(0.5);
    CHECK(gcs.last_ack().command == 400 && gcs.last_ack().result == 0 && flight.armed(), "arm: sent over the line, answered, done");
    gcs.takeoff(5);  run(14.0);
    std::printf("        (the ground station sees %.2f m, mode %s)\n", gcs.state().rel_alt_m, GcsLink::mode_name(gcs.state().custom_mode));
    CHECK(gcs.state().rel_alt_m > 4.0 && gcs.state().rel_alt_m < 6.5, "take off to 5 m: the ground station sees the drone at about 5 m");
    CHECK(drone_end.dropped() == 0, "still nothing thrown away");

    gcs.land();  run(25.0);
    CHECK(!flight.armed(), "land: the drone comes down and stops its motors");
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail;
}
