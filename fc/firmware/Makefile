# Makefile: build the firmware for the STM32H7 (piece 46).     make            build build/fw.elf and build/fw.bin
#                                                              make size       how much flash and RAM it uses
#                                                              make flash      write it with an ST-Link (needs openocd)
#                                                              make clean
# Needs:  sudo apt install gcc-arm-none-eabi libstdc++-arm-none-eabi-newlib
# FLASH_ORIGIN: where the firmware starts. 0x08000000 = the very start of flash (ST-Link, no bootloader).
#   Later, with a bootloader before it:  make FLASH_ORIGIN=0x08020000 FLASH_LENGTH=1920K
# (recipe lines start with > instead of a tab, so copy and paste cannot break them)
.RECIPEPREFIX := >
PREFIX       ?= arm-none-eabi-
FLASH_ORIGIN ?= 0x08000000
FLASH_LENGTH ?= 2048K
WERROR       ?=                      # make WERROR=-Werror   turns warnings into errors

CC      = $(PREFIX)gcc
CXX     = $(PREFIX)g++
OBJCOPY = $(PREFIX)objcopy
SIZE    = $(PREFIX)size

ARCH    = -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
ROOT    = ..
INC     = -I. -I$(ROOT)/vehicle/quad -I$(ROOT)/hal -I$(ROOT)/libs
COMMON  = $(ARCH) -Os -g3 -ffunction-sections -fdata-sections -Wall -Wextra $(WERROR)
CFLAGS  = $(COMMON) -std=c11 $(INC)
CXXFLAGS= $(COMMON) -std=c++17 -fno-exceptions -fno-rtti -fno-use-cxa-atexit -fno-threadsafe-statics $(INC)
LDFLAGS = $(ARCH) -nostartfiles -specs=nano.specs -specs=nosys.specs -T build/linker.ld -Wl,--gc-sections \
          -Wl,-Map=build/fw.map -Wl,--print-memory-usage

FLIGHT  = $(filter-out %mixer_build.cpp,$(wildcard $(ROOT)/vehicle/quad/*.cpp))
OBJS    = build/startup.o build/main.o build/app.o $(patsubst $(ROOT)/vehicle/quad/%.cpp,build/flight_%.o,$(FLIGHT))

all: build/fw.elf build/fw.bin

build:
>mkdir -p build

build/linker.ld: linker.ld.in | build
>$(CC) -E -P -x c -DFLASH_ORIGIN=$(FLASH_ORIGIN) -DFLASH_LENGTH=$(FLASH_LENGTH) $< -o $@

build/startup.o: startup.c h7_regs.h | build
>$(CC) $(CFLAGS) -c $< -o $@
build/main.o: main.cpp app.h board.h h7_regs.h | build
>$(CXX) $(CXXFLAGS) -c $< -o $@
build/app.o: app.cpp app.h board.h | build
>$(CXX) $(CXXFLAGS) -c $< -o $@
build/flight_%.o: $(ROOT)/vehicle/quad/%.cpp | build
>$(CXX) $(CXXFLAGS) -c $< -o $@

build/fw.elf: $(OBJS) build/linker.ld
>$(CXX) $(OBJS) $(LDFLAGS) -lm -o $@
build/fw.bin: build/fw.elf
>$(OBJCOPY) -O binary $< $@

size: build/fw.elf
>$(SIZE) $<

flash: build/fw.elf
>openocd -f interface/stlink.cfg -f target/stm32h7x.cfg -c "program build/fw.elf verify reset exit"

clean:
>rm -rf build

.PHONY: all size flash clean

# ---- HITL firmware:   make hitl    ->  build/hitl.bin      make hitl-flash (ST-Link) ----
HITL_OBJS = build/startup.o build/hitl_main.o build/hitl_mav.o $(patsubst $(ROOT)/vehicle/quad/%.cpp,build/flight_%.o,$(FLIGHT))
hitl: build/hitl.elf build/hitl.bin
# the MAVLink side of the board (batch 3). FC_NO_FILES: the board cannot save parameters to a file.
HITL_INC = -I$(ROOT)/link -isystem $(ROOT)/third_party/mavlink/common -DFC_NO_FILES -D_GNU_SOURCE
build/hitl_main.o: hitl_main.cpp hitl_app.h h7_regs.h $(ROOT)/libs/hitl_proto.h | build
>$(CXX) $(CXXFLAGS) $(HITL_INC) -c $< -o $@
build/hitl_mav.o: $(ROOT)/link/mav_vehicle.cpp | build
>$(CXX) $(CXXFLAGS) $(HITL_INC) -Wno-address-of-packed-member -c $< -o $@
build/hitl.elf: $(HITL_OBJS) build/linker.ld
>$(CXX) $(HITL_OBJS) $(LDFLAGS) -lm -o $@
build/hitl.bin: build/hitl.elf
>$(OBJCOPY) -O binary $< $@
hitl-flash: build/hitl.elf
>openocd -f interface/stlink.cfg -f target/stm32h7x.cfg -c "program build/hitl.elf verify reset exit"
.PHONY: hitl hitl-flash

# rebuild an object when a header it includes changes (without this, old objects can disagree about sizes)
COMMON += -MMD -MP
-include $(wildcard build/*.d)
