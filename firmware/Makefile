# DeskDozer firmware for the AVR128DB48 Curiosity Nano
#
#   make            build build/deskdozer.elf and .hex
#   make flash      build, then program the board through the debugger on the Nano
#   make test       build and run the unit tests on the laptop (no board needed)
#   make coverage   show how much of each firmware file the tests execute
#   make sim-log    build build/host/sim_log, which prints simulated robot logs
#   make format     run clang-format on every C file
#   make size       flash and RAM use
#   make info       show which tools were found
#   make clean      delete build/
#
#   make flash-cliff-block-test   build and flash the SRS-07 test build (see README.md)
#   make flash-contact-probe      build and flash the SRS-06 test build, where PE3 copies the contact flag
#
# The compiler is avr-gcc together with Microchip's AVR-Dx device pack, which
# holds the AVR128DB48 register definitions. Both come with MPLAB X and XC8,
# the course toolchain. Any path can be overridden on the command line:
#   make XC8_DIR=/Applications/microchip/xc8/v3.10
#   make CC=avr-gcc DFP=/path/to/AVR-Dx_DFP/2.4.286

TARGET := deskdozer
MCU    := avr128db48
BUILD  := build

# Source folders. Headers are found by name, so #include "drive.h" works from anywhere.
SRC_DIRS := src src/drivers src/control src/comms
INCLUDES := $(addprefix -I,$(SRC_DIRS))

# ---- Toolchain discovery -----------------------------------------------------

newest = $(lastword $(sort $(wildcard $(1))))

XC8_DIR ?= $(patsubst %/bin/xc8-cc,%,$(call newest,/Applications/microchip/xc8/v*/bin/xc8-cc))

# Prefer a pack that MPLAB X downloaded to the home folder, else the bundled one.
DFP ?= $(call newest,$(HOME)/.mchp_packs/Microchip/AVR-Dx_DFP/*)
ifeq ($(strip $(DFP)),)
DFP := $(call newest,/Applications/microchip/mplabx/*/packs/Microchip/AVR-Dx_DFP/*)
endif

# Use the avr-gcc that ships with XC8 if it is installed, else the one on the PATH.
AVRBIN  ?= $(if $(wildcard $(XC8_DIR)/avr/bin/avr-gcc),$(XC8_DIR)/avr/bin/,)
CC      := $(AVRBIN)avr-gcc
OBJCOPY := $(AVRBIN)avr-objcopy
SIZE    := $(AVRBIN)avr-size
AVRDUDE ?= avrdude
HOSTCC  ?= cc
CLANG_FORMAT ?= $(or $(shell command -v clang-format 2>/dev/null),$(firstword $(wildcard /Applications/Xcode.app/Contents/Developer/Toolchains/XcodeDefault.xctoolchain/usr/bin/clang-format)),clang-format)

# The debugger on the Curiosity Nano (nEDBG), which programs the chip over UPDI.
PROGRAMMER   ?= pkobn_updi
AVRDUDE_PART ?= avr128db48

# ---- Firmware ----------------------------------------------------------------

SRCS := $(sort $(foreach dir,$(SRC_DIRS),$(wildcard $(dir)/*.c)))
OBJS := $(addprefix $(BUILD)/,$(notdir $(SRCS:.c=.o)))
DEPS := $(OBJS:.o=.d)
ELF  := $(BUILD)/$(TARGET).elf
HEX  := $(BUILD)/$(TARGET).hex

vpath %.c $(SRC_DIRS)

TARGET_FLAGS := -mmcu=$(MCU) -B "$(DFP)/gcc/dev/$(MCU)" -isystem "$(DFP)/include"

# -O2 is the highest level the free XC8 license allows.
CFLAGS := $(TARGET_FLAGS) -std=gnu99 -O2 -g $(INCLUDES) \
          -Wall -Wextra -Wshadow -Wundef -Wstrict-prototypes -Wmissing-prototypes \
          -ffunction-sections -fdata-sections -fshort-enums -fno-common \
          -funsigned-char -funsigned-bitfields $(EXTRA_CFLAGS)
LDFLAGS := $(TARGET_FLAGS) -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map

.DEFAULT_GOAL := all
.PHONY: all check flash size info clean test coverage format sim-log cliff-block-test flash-cliff-block-test contact-probe flash-contact-probe FORCE
.DELETE_ON_ERROR:

all: check $(HEX)
	@"$(SIZE)" $(ELF)

check:
	@command -v "$(CC)" >/dev/null 2>&1 || { echo "error: avr-gcc not found ($(CC)). Install MPLAB XC8, or pass XC8_DIR= or CC=."; exit 1; }
	@test -d "$(DFP)/gcc/dev/$(MCU)" || { echo "error: AVR-Dx device pack not found. Open MPLAB X once so it installs its packs, or pass DFP=/path/to/AVR-Dx_DFP/<version>."; exit 1; }

# The compiler flags are written to a stamp file, and every object depends on
# it. Changing a flag (for example EXTRA_CFLAGS) therefore rebuilds everything,
# so a build made with one set of flags can never be flashed as another.
$(BUILD)/cflags.stamp: FORCE | $(BUILD)
	@printf '%s\n' '$(CC) $(CFLAGS)' | cmp -s - $@ || printf '%s\n' '$(CC) $(CFLAGS)' > $@

$(BUILD)/%.o: %.c $(BUILD)/cflags.stamp | $(BUILD)
	$(CC) $(CFLAGS) -MMD -MP -c -o $@ $<

$(ELF): $(OBJS)
	$(CC) $(LDFLAGS) -o $@ $(OBJS)

$(HEX): $(ELF)
	"$(OBJCOPY)" -O ihex -R .eeprom -R .fuse -R .lock -R .signature -R .user_signatures $< $@

$(BUILD) $(BUILD)/host:
	@mkdir -p $@

# Quit MPLAB X first, because only one program can hold the debugger at a time.
flash: all
	"$(AVRDUDE)" -c $(PROGRAMMER) -p $(AVRDUDE_PART) -U flash:w:$(HEX):i

# The SRS-07 test build freezes the main loop once the motors start. It lives
# in its own folder and has its own flash target, so it cannot be mixed up
# with the normal build. Run "make flash" afterward to go back.
cliff-block-test:
	$(MAKE) BUILD=build/cliff-block-test EXTRA_CFLAGS=-DCLIFF_BLOCK_TEST all

flash-cliff-block-test:
	$(MAKE) BUILD=build/cliff-block-test EXTRA_CFLAGS=-DCLIFF_BLOCK_TEST flash

# The SRS-06 test build: PE3 shows the blade contact flag instead of the
# control-task timing, so an oscilloscope can compare it with the FSR voltage.
contact-probe:
	$(MAKE) BUILD=build/contact-probe EXTRA_CFLAGS=-DCONTACT_PROBE all

flash-contact-probe:
	$(MAKE) BUILD=build/contact-probe EXTRA_CFLAGS=-DCONTACT_PROBE flash

size: all
	@"$(SIZE)" -A $(ELF) | grep -E "^\.(text|data|rodata|bss|noinit) |^section"

info:
	@echo "compiler    : $(CC)"
	@echo "device pack : $(DFP)"
	@echo "avrdude     : $(AVRDUDE)  (-c $(PROGRAMMER) -p $(AVRDUDE_PART))"
	@echo "sources     : $(SRCS)"

clean:
	rm -rf build

# ---- Unit tests on the laptop --------------------------------------------------
#
# Everything in src/control and src/comms is free of hardware access, so it is
# compiled for the laptop and run there with the address and undefined
# behavior sanitizers switched on. The drivers and commands.c are tested too,
# against fake registers (see further down).

HOST_CFLAGS := -std=c99 -O1 -g -Wall -Wextra -Wshadow -Werror \
               -fsanitize=address,undefined -fno-sanitize-recover=undefined $(INCLUDES) -Itest
HOST_HEADERS := $(foreach dir,$(SRC_DIRS) test,$(wildcard $(dir)/*.h))

CONTROL := src/control
COMMS   := src/comms

UNITS_SRCS   := $(CONTROL)/quad.c $(CONTROL)/speed.c $(CONTROL)/pi.c $(CONTROL)/fit.c $(CONTROL)/looptime.c $(COMMS)/fmt.c $(COMMS)/cmd.c
DRIVE_SRCS   := $(CONTROL)/drive.c $(CONTROL)/speed.c $(CONTROL)/pi.c $(CONTROL)/fit.c
PACKET_SRCS  := $(COMMS)/packet.c
CONSOLE_SRCS := $(COMMS)/console.c $(COMMS)/cmd.c $(COMMS)/packet.c
SENSOR_SRCS  := $(CONTROL)/cliff.c $(CONTROL)/gyro_bias.c src/drivers/imu.c
SIMLOG_SRCS  := $(DRIVE_SRCS) $(CONTROL)/looptime.c $(COMMS)/fmt.c $(COMMS)/report.c
REPORT_SRCS  := $(COMMS)/report.c $(COMMS)/fmt.c $(CONTROL)/looptime.c $(CONTROL)/fit.c $(CONTROL)/speed.c

# Sprint 2: navigation, pushing and the blade and range sensors.
GEOM_SRCS    := $(CONTROL)/trig.c $(CONTROL)/geom.c
PLAN_SRCS    := $(CONTROL)/grid.c $(CONTROL)/astar.c $(GEOM_SRCS)
PUSH_SRCS    := $(CONTROL)/push_plan.c $(GEOM_SRCS)
ODOM_SRCS    := $(CONTROL)/odom.c $(GEOM_SRCS)
FOLLOW_SRCS  := $(CONTROL)/follow.c $(ODOM_SRCS) $(DRIVE_SRCS)
ANALOG_SRCS  := $(CONTROL)/blade.c $(CONTROL)/range.c

$(BUILD)/host/test_units: test/test_units.c $(UNITS_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -Wconversion -o $@ test/test_units.c $(UNITS_SRCS)

$(BUILD)/host/test_drive_sim: test/test_drive_sim.c $(DRIVE_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -o $@ test/test_drive_sim.c $(DRIVE_SRCS) -lm

$(BUILD)/host/test_packet: test/test_packet.c $(PACKET_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -Wconversion -o $@ test/test_packet.c $(PACKET_SRCS)

$(BUILD)/host/test_console: test/test_console.c $(CONSOLE_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -Wconversion -o $@ test/test_console.c $(CONSOLE_SRCS)

$(BUILD)/host/test_sensors: test/test_sensors.c $(SENSOR_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -Wconversion -o $@ test/test_sensors.c $(SENSOR_SRCS)

# Prints lines in the robot's format from the motor model, for trying the tools without a robot.
$(BUILD)/host/sim_log: test/sim_log.c $(SIMLOG_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -o $@ test/sim_log.c $(SIMLOG_SRCS) -lm

sim-log: $(BUILD)/host/sim_log

$(BUILD)/host/test_report: test/test_report.c $(REPORT_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -Wconversion -o $@ test/test_report.c $(REPORT_SRCS)

$(BUILD)/host/test_geom: test/test_geom.c $(GEOM_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -Wconversion -o $@ test/test_geom.c $(GEOM_SRCS) -lm

$(BUILD)/host/test_plan: test/test_plan.c $(PLAN_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -Wconversion -o $@ test/test_plan.c $(PLAN_SRCS) -lm

$(BUILD)/host/test_push: test/test_push.c $(PUSH_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -Wconversion -o $@ test/test_push.c $(PUSH_SRCS) -lm

$(BUILD)/host/test_odom: test/test_odom.c $(ODOM_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -Wconversion -o $@ test/test_odom.c $(ODOM_SRCS) -lm

# The follower against the motor model, so it is built like test_drive_sim.
$(BUILD)/host/test_follow: test/test_follow.c $(FOLLOW_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -o $@ test/test_follow.c $(FOLLOW_SRCS) -lm

$(BUILD)/host/test_analog: test/test_analog.c $(ANALOG_SRCS) $(HOST_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) -Wconversion -o $@ test/test_analog.c $(ANALOG_SRCS)

HOST_TESTS := test_units test_drive_sim test_packet test_console test_sensors test_report \
              test_geom test_plan test_push test_odom test_follow test_analog

# ---- Driver and command tests against fake registers ---------------------------
#
# The register level drivers and commands.c include <avr/io.h>. For these
# tests that name resolves to test/fake_avr/avr/io.h, which pulls in the real
# device header for the register layouts and bit masks and then points every
# register at ordinary memory. A test can set a register, call a driver or an
# interrupt handler, and check what was written. See the comment in that
# header for what this cannot show.
#
# The device header comes from the device pack, so these tests are skipped on
# a machine that does not have it.

FAKE_AVR      := -Itest/fake_avr -isystem "$(DFP)/include/avr"
FAKE_HEADERS  := $(wildcard test/fake_avr/avr/*.h)
DRIVER_SRCS   := test/fake_avr/fake_avr.c $(sort $(wildcard src/drivers/*.c)) $(CONTROL)/cliff.c $(CONTROL)/gyro_bias.c $(CONTROL)/quad.c
COMMANDS_SRCS := src/commands.c $(COMMS)/cmd.c $(COMMS)/console.c $(COMMS)/fmt.c $(COMMS)/packet.c $(COMMS)/report.c \
                 $(CONTROL)/drive.c $(CONTROL)/fit.c $(CONTROL)/looptime.c $(CONTROL)/pi.c $(CONTROL)/speed.c test/fake_avr/fake_avr.c

$(BUILD)/host/test_drv_%: test/test_drv_%.c $(DRIVER_SRCS) $(HOST_HEADERS) $(FAKE_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) $(FAKE_AVR) -o $@ $< $(DRIVER_SRCS)

$(BUILD)/host/test_commands: test/test_commands.c $(COMMANDS_SRCS) $(HOST_HEADERS) $(FAKE_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) $(FAKE_AVR) -o $@ test/test_commands.c $(COMMANDS_SRCS) -lm

# main.c is included by its test directly, so it is a dependency and not a source to link.
MAIN_SRCS := $(CONTROL)/looptime.c test/fake_avr/fake_avr.c

$(BUILD)/host/test_main: test/test_main.c src/main.c $(MAIN_SRCS) $(HOST_HEADERS) $(FAKE_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) $(FAKE_AVR) -o $@ test/test_main.c $(MAIN_SRCS)

# The same command tests again, built the way the SRS-07 test firmware is built.
$(BUILD)/host/test_commands_cliff_block: test/test_commands.c $(COMMANDS_SRCS) $(HOST_HEADERS) $(FAKE_HEADERS) | $(BUILD)/host
	$(HOSTCC) $(HOST_CFLAGS) $(FAKE_AVR) -DCLIFF_BLOCK_TEST -o $@ test/test_commands.c $(COMMANDS_SRCS) -lm

ifneq ($(wildcard $(DFP)/include/avr/ioavr128db48.h),)
HOST_TESTS += test_drv_motion test_drv_uart test_drv_adc_twi test_main test_commands test_commands_cliff_block
else
$(info note: AVR-Dx device pack not found, so the driver and command tests are skipped)
endif

test: $(addprefix $(BUILD)/host/,$(HOST_TESTS))
	@for t in $(HOST_TESTS); do $(BUILD)/host/$$t || exit 1; done
	@PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s test -p 'test_*.py'

# ---- Coverage -----------------------------------------------------------------
#
# Rebuilds every test with clang's coverage instrumentation, runs them, and
# prints for each firmware file how many of its lines the tests executed.
# The full listing with the lines that never ran goes to build/cov/lines.txt.
# Needs clang with llvm-profdata and llvm-cov (on macOS they come with Xcode).

LLVM_PROFDATA ?= $(if $(shell command -v llvm-profdata 2>/dev/null),llvm-profdata,xcrun llvm-profdata)
LLVM_COV      ?= $(if $(shell command -v llvm-cov 2>/dev/null),llvm-cov,xcrun llvm-cov)
COV           := $(BUILD)/cov
COV_CC        := $(HOSTCC) -std=c99 -O0 -g -w -fprofile-instr-generate -fcoverage-mapping $(INCLUDES) -Itest

coverage:
	@rm -rf $(COV) && mkdir -p $(COV)
	@$(COV_CC) -o $(COV)/test_units test/test_units.c $(UNITS_SRCS)
	@$(COV_CC) -o $(COV)/test_drive_sim test/test_drive_sim.c $(DRIVE_SRCS) -lm
	@$(COV_CC) -o $(COV)/test_packet test/test_packet.c $(PACKET_SRCS)
	@$(COV_CC) -o $(COV)/test_console test/test_console.c $(CONSOLE_SRCS)
	@$(COV_CC) -o $(COV)/test_sensors test/test_sensors.c $(SENSOR_SRCS)
	@$(COV_CC) -o $(COV)/test_report test/test_report.c $(REPORT_SRCS)
	@$(COV_CC) -o $(COV)/test_geom test/test_geom.c $(GEOM_SRCS) -lm
	@$(COV_CC) -o $(COV)/test_plan test/test_plan.c $(PLAN_SRCS) -lm
	@$(COV_CC) -o $(COV)/test_push test/test_push.c $(PUSH_SRCS) -lm
	@$(COV_CC) -o $(COV)/test_odom test/test_odom.c $(ODOM_SRCS) -lm
	@$(COV_CC) -o $(COV)/test_follow test/test_follow.c $(FOLLOW_SRCS) -lm
	@$(COV_CC) -o $(COV)/test_analog test/test_analog.c $(ANALOG_SRCS)
	@for t in motion uart adc_twi; do $(COV_CC) $(FAKE_AVR) -o $(COV)/test_drv_$$t test/test_drv_$$t.c $(DRIVER_SRCS) || exit 1; done
	@$(COV_CC) $(FAKE_AVR) -o $(COV)/test_main test/test_main.c $(MAIN_SRCS)
	@$(COV_CC) $(FAKE_AVR) -o $(COV)/test_commands test/test_commands.c $(COMMANDS_SRCS) -lm
	@$(COV_CC) $(FAKE_AVR) -DCLIFF_BLOCK_TEST -o $(COV)/test_commands_cliff_block test/test_commands.c $(COMMANDS_SRCS) -lm
	@for t in $(HOST_TESTS); do LLVM_PROFILE_FILE=$(COV)/$$t.profraw $(COV)/$$t >/dev/null || exit 1; done
	@$(LLVM_PROFDATA) merge -o $(COV)/all.profdata $(COV)/*.profraw
	@$(LLVM_COV) show $(addprefix -object $(COV)/,$(HOST_TESTS)) -instr-profile=$(COV)/all.profdata > $(COV)/lines.txt 2>/dev/null
	@$(LLVM_COV) report $(addprefix -object $(COV)/,$(HOST_TESTS)) -instr-profile=$(COV)/all.profdata 2>/dev/null \
		| awk 'BEGIN { printf "%-30s %8s %8s %9s\n", "file", "lines", "not run", "covered" } \
		       /src\// && !/\.h / { n = split($$1, part, "/firmware/"); printf "%-30s %8s %8s %9s\n", part[n], $$8, $$9, $$10; lines += $$8; missed += $$9 } \
		       END { if (lines > 0) printf "%-30s %8d %8d %8.2f%%\n", "all firmware source", lines, missed, 100 * (lines - missed) / lines }'
	@echo "Lines that never ran are marked with a count of 0 in $(COV)/lines.txt"

format:
	$(CLANG_FORMAT) -i $(foreach dir,$(SRC_DIRS) test test/fake_avr test/fake_avr/avr,$(wildcard $(dir)/*.c $(dir)/*.h))

-include $(DEPS)
