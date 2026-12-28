# tools/batch3_part4.py: changes for batch 3 (data only; tools/batch3.py applies them)
H = []
H.append(('firmware/hitl_app.h', r'''        p.est.tilt_gain = 0;  p.est.bias_gain = 0;       // the same as the viewer
        p.start_armed = false;  p.idle_until_takeoff = true;
        f_ = new (mem_) Flight(p);
        t_us_ = 0;  imu_ = ImuSample{};  baro_ = BaroSample{};  mag_ = MagSample{};  gps_ = GpsSample{};  motors_ = MotorCommand{};
''', r'''        p.est.tilt_gain = 0;  p.est.bias_gain = 0;       // the same as the viewer
        p.start_armed = false;  p.idle_until_takeoff = !cfg_.autopilot;      // as an autopilot: the same as sitl
        f_ = new (mem_) Flight(p);
        if (mav_) { mav_->~MavVehicle();  mav_ = nullptr; }
        wire_.clear();
        if (cfg_.autopilot) mav_ = new (mav_mem_) MavVehicle(wire_, 1, "");
        t_us_ = 0;  imu_ = ImuSample{};  baro_ = BaroSample{};  mag_ = MagSample{};  gps_ = GpsSample{};  motors_ = MotorCommand{};
'''))
H.append(('firmware/hitl_app.h', r'''    Flight* f_ = nullptr;
    hitl::Decoder dec_;  hitl::CfgMsg cfg_{};  bool have_cfg_ = false;
''', r'''    Flight* f_ = nullptr;
    alignas(MavVehicle) unsigned char mav_mem_[sizeof(MavVehicle)];
    MavVehicle* mav_ = nullptr;  BoardWire wire_;
    hitl::Decoder dec_;  hitl::CfgMsg cfg_{};  bool have_cfg_ = false;
'''))
H.append(('firmware/hitl_main.cpp', r'''// NO motor pin is ever set up here: the motor numbers only travel back to the PC.
#include <stdint.h>
#include "h7_regs.h"
''', r'''// NO motor pin is ever set up here: the motor numbers only travel back to the PC.
// Since batch 3 the board can also answer the ground station itself (MAVLink). That code uses a little memory on
// demand, so this HITL build has a small heap in the big RAM. The flight code itself still asks for none.
#include <stdint.h>
#include <stdlib.h>
#include "h7_regs.h"
'''))
H.append(('firmware/hitl_main.cpp', r'''
// Nothing is ever deleted (there is no heap). This keeps the C library's free() and malloc() out of the firmware.
void operator delete(void*) noexcept {}
void operator delete(void*, unsigned int) noexcept {}

''', r'''
// A 64 KB heap for the MAVLink code (its message queue and text), in the AXI SRAM, which nothing else uses.
__attribute__((section(".axi_sram"), aligned(8))) static char g_heap[64 * 1024];
extern "C" void* _sbrk(int n) {
    static int used = 0;
    if (used + n > (int)sizeof g_heap || used + n < 0) return (void*)-1;
    char* at = g_heap + used;  used += n;  return at;
}
// plain new and delete, without the C++ library's error reporting (it would add a lot of code)
void* operator new(size_t n) { void* p = malloc(n ? n : 1);  while (!p) {}  return p; }
void* operator new[](size_t n) { return operator new(n); }
void operator delete(void* p) noexcept { free(p); }
void operator delete[](void* p) noexcept { free(p); }
void operator delete(void* p, unsigned int) noexcept { free(p); }
void operator delete[](void* p, unsigned int) noexcept { free(p); }

'''))
H.append(('firmware/hitl_main.cpp', r'''    speed_up();
    uart_start();
''', r'''    speed_up();
    for (char& c : g_heap) c = 0;                          // this RAM has error checking: write it once before use
    uart_start();
'''))
H.append(('firmware/hitl_main.cpp', r'''    app.cycles = cycle_count;
    static uint8_t out[hitl::MAX_WIRE];
    uint32_t last = DWT_CYCCNT;
''', r'''    app.cycles = cycle_count;
    static uint8_t out[HitlApp::OUT_MAX];
    uint32_t last = DWT_CYCCNT;
'''))
H.append(('firmware/Makefile', r'''# ---- HITL firmware:   make hitl    ->  build/hitl.bin      make hitl-flash (ST-Link) ----
HITL_OBJS = build/startup.o build/hitl_main.o $(patsubst $(ROOT)/vehicle/quad/%.cpp,build/flight_%.o,$(FLIGHT))
hitl: build/hitl.elf build/hitl.bin
build/hitl_main.o: hitl_main.cpp hitl_app.h h7_regs.h $(ROOT)/libs/hitl_proto.h | build
>$(CXX) $(CXXFLAGS) -c $< -o $@
build/hitl.elf: $(HITL_OBJS) build/linker.ld
''', r'''# ---- HITL firmware:   make hitl    ->  build/hitl.bin      make hitl-flash (ST-Link) ----
HITL_OBJS = build/startup.o build/hitl_main.o build/hitl_mav.o $(patsubst $(ROOT)/vehicle/quad/%.cpp,build/flight_%.o,$(FLIGHT))
hitl: build/hitl.elf build/hitl.bin
# the MAVLink side of the board (batch 3). FC_NO_FILES: the board cannot save parameters to a file.
HITL_INC = -I$(ROOT)/link -isystem $(ROOT)/third_party/mavlink/common -DFC_NO_FILES -D_GNU_SOURCE
build/hitl_main.o: hitl_main.cpp hitl_app.h h7_regs.h $(ROOT)/libs/hitl_proto.h | build
>$(CXX) $(CXXFLAGS) $(HITL_INC) -c $< -o $@
build/hitl_mav.o: $(ROOT)/link/mav_vehicle.cpp | build
>$(CXX) $(CXXFLAGS) $(HITL_INC) -Wno-address-of-packed-member -c $< -o $@
build/hitl.elf: $(HITL_OBJS) build/linker.ld
'''))
H.append(('tools/sitl.cpp', r'''//   ./build/sitl --serial /dev/ttyUSB0 --baud 57600     talk over a serial port instead of UDP (piece 44)
//   ./build/sitl --tcp 5760                             be a TCP server, like ArduPilot's simulator: Mission Planner connects to it (piece 58)
''', r'''//   ./build/sitl --serial /dev/ttyUSB0 --baud 57600     talk over a serial port instead of UDP (piece 44)
//   ./build/sitl --bad-sensors                         give the sensors errors, to practise calibration (SETUP > Calibrate)
//   ./build/sitl --hitl /dev/ttyACM0                   the flight code runs on the BOARD; this program is only the world and the radio
//   ./build/sitl --tcp 5760                             be a TCP server, like ArduPilot's simulator: Mission Planner connects to it (piece 58)
'''))
H.append(('tools/sitl.cpp', r'''#include "hal_sim.h"
#include "mav_vehicle.h"
''', r'''#include "hal_sim.h"
#include "hitl_host.h"
#include "mav_split.h"
#include "mav_vehicle.h"
'''))
H.append(('tools/sitl.cpp', r'''int main(int argc, char** argv) {
    int tcp_port = 0;  bool perfect = false;  double seconds = 1e18, speed = 1.0;  int listen_port = 14540, to_port = 14550, baud = 57600;  std::string to_host = "127.0.0.1", serial_dev;
    for (int i = 1; i < argc; ++i) {
''', r'''int main(int argc, char** argv) {
    int tcp_port = 0;  bool perfect = false;  double seconds = 1e18, speed = 1.0;  int listen_port = 14540, to_port = 14550, baud = 57600;  std::string to_host = "127.0.0.1", serial_dev, hitl_dev;  bool bad_sensors = false;
    for (int i = 1; i < argc; ++i) {
'''))
H.append(('tools/sitl.cpp', r'''        else if (a == "--perfect") perfect = true;
        else if (a == "--speed" && i + 1 < argc) speed = std::atof(argv[++i]);
''', r'''        else if (a == "--perfect") perfect = true;
        else if (a == "--bad-sensors") bad_sensors = true;
        else if (a == "--hitl" && i + 1 < argc) hitl_dev = argv[++i];
        else if (a == "--speed" && i + 1 < argc) speed = std::atof(argv[++i]);
'''))
H.append(('tools/sitl.cpp', r'''    hal.sim().set_motor_speed_to(0);
    Flight flight(fp);
''', r'''    hal.sim().set_motor_speed_to(0);
    if (bad_sensors) hal.faults = {{0.35, -0.25, 0.40}, {1.02, 0.98, 1.015}, {0.02, -0.015, 0.01}, {12, -8, 6}};
    Flight flight(fp);
'''))
H.append(('tools/sitl.cpp', r'''    Transport& wire = *wire_owner;
    MavVehicle mav(wire, 1, FLIGHT_PARAMS_PATH);

''', r'''    Transport& wire = *wire_owner;
    HitlHost board;
    if (!hitl_dev.empty()) {
        if (!board.connect(hitl_dev, fp, 921600, true)) { std::fprintf(stderr, "sitl: %s\n", board.error.c_str());  return 1; }
        std::printf("sitl: the board on %s is flying. Saved parameters on this computer are NOT sent to it.\n", hitl_dev.c_str());
    }
    MavVehicle mav(wire, 1, FLIGHT_PARAMS_PATH);
    mav.sim_pose = [](void* who, int what, double roll, double pitch) { static_cast<HalSim*>(who)->bench(what, roll * geo::PI / 180, pitch * geo::PI / 180); };
    mav.sim_pose_who = &hal;

'''))
H.append(('tools/sitl.cpp', r'''            owed -= period;  sim_t += period;
            flight.set_attitude_target(0, 0, 0, 0);                   // level; the throttle is the height loop's business
            hal.tick();
''', r'''            owed -= period;  sim_t += period;
            if (board.connected()) {                                  // the flight code is on the board
                hal.tick();
                uint8_t in[512];
                for (size_t n; (n = wire.recv(in, sizeof in)) > 0;) board.mav_up(in, n);
                const LinkExtras x = extras_from_sim(hal, home, qp);
                board.step_auto(hal, x.volts, x.amps, x.remaining_pct);
                mav_split(board.mav_down, [&](const uint8_t* d, size_t n) { wire.send(d, n); });
                if (!board.connected()) { std::fprintf(stderr, "sitl: %s\n", board.error.c_str());  g_stop = 1;  break; }
                continue;
            }
            flight.set_attitude_target(0, 0, 0, 0);                   // level; the throttle is the height loop's business
            if (flight.armed() && hal.on_bench()) hal.bench(0);       // an armed drone is not in anyone's hand
            hal.tick();
'''))
H.append(('tools/hitl_fake_board.cpp', r'''    static HitlApp app;
    uint8_t in[256], out[hitl::MAX_WIRE];
    for (;;) {
''', r'''    static HitlApp app;
    uint8_t in[256], out[HitlApp::OUT_MAX];
    for (;;) {
'''))
H.append(('CMakeLists.txt', r'''  target_link_libraries(sitl hal_sim flight mavlink_link)
  target_compile_definitions(sitl PRIVATE CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\"
''', r'''  target_link_libraries(sitl hal_sim flight mavlink_link)
  target_include_directories(sitl PRIVATE link)
  target_compile_definitions(sitl PRIVATE CFG_PATH=\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\"
'''))
H.append(('CMakeLists.txt', r'''# ---- HITL: the board in the loop ----
quad_test(test_hitl flight)
target_include_directories(test_hitl PRIVATE firmware)
''', r'''# ---- HITL: the board in the loop ----
quad_test(test_hitl flight mavlink_link)
target_include_directories(test_hitl PRIVATE firmware)
'''))
H.append(('CMakeLists.txt', r'''target_include_directories(hitl_fake_board PRIVATE firmware)
target_link_libraries(hitl_fake_board flight)
add_executable(hitl_fly tools/hitl_fly.cpp)
''', r'''target_include_directories(hitl_fake_board PRIVATE firmware)
target_link_libraries(hitl_fake_board mavlink_link)
add_executable(hitl_fly tools/hitl_fly.cpp)
'''))
H.append(('CMakeLists.txt', r'''quad_test(test_batch2 hal_sim flight mavlink_link)   # mission actions, rally points, no-go shapes
''', r'''quad_test(test_batch2 hal_sim flight mavlink_link)   # mission actions, rally points, no-go shapes

quad_test(test_batch3 hal_sim flight mavlink_link)   # KML, log compare, call-outs, calibration, the board as autopilot
target_include_directories(test_batch3 PRIVATE firmware)
'''))
