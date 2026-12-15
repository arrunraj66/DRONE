#!/usr/bin/env python3
# piece 44: MAVLink over a serial port. sitl and gcs get  --serial <port> --baud <rate>.
# Safe: a file is changed only if every old text is found exactly once; a file that already has the change is skipped.
# Backups are kept next to each file as <name>.bak_piece44.
import sys, shutil
def patch(path, edits, done_mark):
    s = open(path).read()
    if done_mark in s:
        print(path, ": already applied, skipped"); return
    for old, new in edits:
        n = s.count(old)
        if n != 1:
            print(path, ": expected 1 match, found", n, "for:", old[:70].replace("\n", " ")); sys.exit(1)
    for old, new in edits: s = s.replace(old, new)
    shutil.copy(path, path + ".bak_piece44")
    open(path, "w").write(s)
    print(path, ": patched (", len(edits), "changes, backup", path + ".bak_piece44)")

patch('CMakeLists.txt', [
 (r'''  quad_test(test_mavlink hal_sim flight mavlink_link)
  add_executable(sitl tools/sitl.cpp)
''',
  r'''  quad_test(test_mavlink hal_sim flight mavlink_link)
  quad_test(test_serial hal_sim flight mavlink_link)
  add_executable(sitl tools/sitl.cpp)
'''),
], done_mark='quad_test(test_serial hal_sim flight mavlink_link)')

patch('tools/sitl.cpp', [
 (r'''//   ./build/sitl --to 127.0.0.1:14550 --listen 14540
#include <algorithm>
#include <chrono>
''',
  r'''//   ./build/sitl --to 127.0.0.1:14550 --listen 14540
//   ./build/sitl --serial /dev/ttyUSB0 --baud 57600     talk over a serial port instead of UDP (piece 44)
#include <algorithm>
#include <memory>
#include <chrono>
'''),
 (r'''#include "sim_extras.h"
#include "udp_transport.h"
''',
  r'''#include "sim_extras.h"
#include "serial_transport.h"
#include "udp_transport.h"
'''),
 (r'''int main(int argc, char** argv) {
    bool perfect = false;  double seconds = 1e18, speed = 1.0;  int listen_port = 14540, to_port = 14550;  std::string to_host = "127.0.0.1";
    for (int i = 1; i < argc; ++i) {
''',
  r'''int main(int argc, char** argv) {
    bool perfect = false;  double seconds = 1e18, speed = 1.0;  int listen_port = 14540, to_port = 14550, baud = 57600;  std::string to_host = "127.0.0.1", serial_dev;
    for (int i = 1; i < argc; ++i) {
'''),
 (r'''        else if (a == "--listen" && i + 1 < argc) listen_port = std::atoi(argv[++i]);
        else if (a == "--to" && i + 1 < argc) {
''',
  r'''        else if (a == "--listen" && i + 1 < argc) listen_port = std::atoi(argv[++i]);
        else if (a == "--serial" && i + 1 < argc) serial_dev = argv[++i];
        else if (a == "--baud" && i + 1 < argc) baud = std::atoi(argv[++i]);
        else if (a == "--to" && i + 1 < argc) {
'''),
 (r'''    Flight flight(fp);
    UdpTransport wire(listen_port, to_host, to_port);
    if (!wire.ok()) return 1;
    MavVehicle mav(wire, 1, FLIGHT_PARAMS_PATH);
    std::printf("sitl: listening on UDP %d, sending to %s:%d, %d saved numbers loaded, %.0fx speed\n",
                listen_port, to_host.c_str(), to_port, loaded, speed);

''',
  r'''    Flight flight(fp);
    std::unique_ptr<Transport> wire_owner;
    if (!serial_dev.empty()) {
        auto s = std::make_unique<SerialTransport>(serial_dev, baud);
        if (!s->ok()) return 1;
        wire_owner = std::move(s);
        std::printf("sitl: serial port %s at %d baud, %d saved numbers loaded, %.0fx speed\n", serial_dev.c_str(), baud, loaded, speed);
    } else {
        auto u = std::make_unique<UdpTransport>(listen_port, to_host, to_port);
        if (!u->ok()) return 1;
        wire_owner = std::move(u);
        std::printf("sitl: listening on UDP %d, sending to %s:%d, %d saved numbers loaded, %.0fx speed\n",
                    listen_port, to_host.c_str(), to_port, loaded, speed);
    }
    Transport& wire = *wire_owner;
    MavVehicle mav(wire, 1, FLIGHT_PARAMS_PATH);

'''),
], done_mark='bool perfect = false;  double seconds = 1e18, speed = 1.0;  int listen_port = 14540, to_port = 14550, baud = 57600;  std::string to_host = "127.0.0.1", serial_dev;')

patch('gcs/gcs.cpp', [
 (r'''#include <cmath>
#include <cstdio>
''',
  r'''#include <cmath>
#include <memory>
#include <cstdio>
'''),
 (r'''#include "plots.h"
#include "udp_transport.h"
''',
  r'''#include "plots.h"
#include "serial_transport.h"
#include "udp_transport.h"
'''),
 (r'''int main(int argc, char** argv) {
    int listen_port = 14550, to_port = 14540;  std::string to_host = "127.0.0.1";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--listen" && i + 1 < argc) listen_port = std::atoi(argv[++i]);
        else if (a == "--to" && i + 1 < argc) {
''',
  r'''int main(int argc, char** argv) {
    int listen_port = 14550, to_port = 14540, baud = 57600;  std::string to_host = "127.0.0.1", serial_dev;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--listen" && i + 1 < argc) listen_port = std::atoi(argv[++i]);
        else if (a == "--serial" && i + 1 < argc) serial_dev = argv[++i];      // e.g. /dev/ttyUSB0 (piece 44)
        else if (a == "--baud" && i + 1 < argc) baud = std::atoi(argv[++i]);
        else if (a == "--to" && i + 1 < argc) {
'''),
 (r'''    }
    UdpTransport wire(listen_port, to_host, to_port);
    if (!wire.ok()) { std::fprintf(stderr, "cannot listen on UDP %d (is another ground station running?)\n", listen_port);  return 1; }
    GcsLink link(wire);
''',
  r'''    }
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
'''),
], done_mark='if (!u->ok()) { std::fprintf(stderr, "cannot listen on UDP %d (is another ground station running?)\\n", listen_port);  return 1; }')
