# tools/hitl01.py: register the HITL programs, add the HITL page to the viewer, add "make hitl" to the firmware.
import shutil, sys
C, V, M, R, A = "CMakeLists.txt", "viewer/flight_viewer.cpp", "firmware/Makefile", "viewer/rail.h", "firmware/app.cpp"
text = {p: open(p, encoding="utf-8").read() for p in (C, V, M, R, A)}
if "test_hitl" in text[C]:
    sys.exit("already patched")
def swap(p, old, new):
    if text[p].count(old) != 1:
        sys.exit("STOP, nothing changed: did not find exactly once in %s: %s" % (p, old[:60]))
    text[p] = text[p].replace(old, new)

text[C] += """
# ---- HITL: the board in the loop ----
quad_test(test_hitl flight)
target_include_directories(test_hitl PRIVATE firmware)
add_executable(hitl_fake_board tools/hitl_fake_board.cpp)
target_include_directories(hitl_fake_board PRIVATE firmware)
target_link_libraries(hitl_fake_board flight)
add_executable(hitl_fly tools/hitl_fly.cpp)
target_include_directories(hitl_fly PRIVATE link)
target_link_libraries(hitl_fly hal_sim flight)
target_compile_definitions(hitl_fly PRIVATE CFG_PATH=\\"${CMAKE_SOURCE_DIR}/config/vehicle.cfg\\" SIM_CFG_PATH=\\"${CMAKE_SOURCE_DIR}/config/sim_sensors.cfg\\")
if(TARGET flight_viewer)
  target_include_directories(flight_viewer PRIVATE link)
endif()
"""
swap(V, '#include "play.h"\n', '#include "play.h"\n#include "hitl_page.h"\n')
swap(V, "    bool z_wait = false;", "    gui::HitlUi hitlui;                              // the board in the loop\n    bool z_wait = false;")
swap(V, "            flight->step(*hal);                     // the flight code reads it and writes the motors\n",
        "            flight->step(*hal);                     // the flight code reads it and writes the motors\n"
        "            hitlui.tick(*hal, *flight, throttle, roll_t, pitch_t, yaw_target);   // HITL: the board's motors instead\n")
swap(V, "} else if (page >= 7) {", "} else if (page == 7) {                          // ---- HITL\n                    hitlui.panel(fp, DS.x);\n                } else if (page > 7) {")
swap(R, "soon = p >= 7;", "soon = p > 7;")
swap(A, "volatile FwStats g_stats;\n", """volatile FwStats g_stats;
#if defined(__arm__)                     // no heap on the board: keeps free() and malloc() out, so it links
void operator delete(void*) noexcept {}
void operator delete(void*, unsigned int) noexcept {}
#endif
""")
text[M] += """
# ---- HITL firmware:   make hitl    ->  build/hitl.bin      make hitl-flash (ST-Link) ----
HITL_OBJS = build/startup.o build/hitl_main.o $(patsubst $(ROOT)/vehicle/quad/%.cpp,build/flight_%.o,$(FLIGHT))
hitl: build/hitl.elf build/hitl.bin
build/hitl_main.o: hitl_main.cpp hitl_app.h h7_regs.h $(ROOT)/libs/hitl_proto.h | build
>$(CXX) $(CXXFLAGS) -c $< -o $@
build/hitl.elf: $(HITL_OBJS) build/linker.ld
>$(CXX) $(HITL_OBJS) $(LDFLAGS) -lm -o $@
build/hitl.bin: build/hitl.elf
>$(OBJCOPY) -O binary $< $@
hitl-flash: build/hitl.elf
>openocd -f interface/stlink.cfg -f target/stm32h7x.cfg -c "program build/hitl.elf verify reset exit"
.PHONY: hitl hitl-flash
"""
for p, t in text.items():
    shutil.copy(p, p + ".bak_hitl01")
    open(p, "w", encoding="utf-8").write(t)
    print("patched", p)
