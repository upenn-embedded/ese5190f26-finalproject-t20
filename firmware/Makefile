TARGET := blink
MCU    := avr128db48
BUILD  := build/blink

newest = $(lastword $(sort $(wildcard $(1))))

XC8_DIR ?= $(patsubst %/bin/xc8-cc,%,$(call newest,/Applications/microchip/xc8/v*/bin/xc8-cc))
DFP ?= $(call newest,$(HOME)/.mchp_packs/Microchip/AVR-Dx_DFP/*)
ifeq ($(strip $(DFP)),)
DFP := $(call newest,/Applications/microchip/mplabx/*/packs/Microchip/AVR-Dx_DFP/*)
endif

AVRBIN  ?= $(if $(wildcard $(XC8_DIR)/avr/bin/avr-gcc),$(XC8_DIR)/avr/bin/,)
CC      := $(AVRBIN)avr-gcc
OBJCOPY := $(AVRBIN)avr-objcopy
SIZE    := $(AVRBIN)avr-size
AVRDUDE ?= avrdude

CFLAGS  := -mmcu=$(MCU) -B "$(DFP)/gcc/dev/$(MCU)" -isystem "$(DFP)/include" \
           -Isrc -std=gnu99 -O2 -g -Wall -Wextra -Werror \
           -ffunction-sections -fdata-sections -MMD -MP
LDFLAGS := -mmcu=$(MCU) -B "$(DFP)/gcc/dev/$(MCU)" -Wl,--gc-sections
LDLIBS  := -lm

ELF := $(BUILD)/$(TARGET).elf
HEX := $(BUILD)/$(TARGET).hex
SOURCES := $(wildcard src/*.c src/uart/*.c src/robot/*.c)
OBJECTS := $(patsubst src/%.c,$(BUILD)/%.o,$(SOURCES))
DEPS := $(OBJECTS:.o=.d)

.DEFAULT_GOAL := all
.PHONY: all check flash clean info

all: check $(HEX)
	@"$(SIZE)" $(ELF)

check:
	@command -v "$(CC)" >/dev/null 2>&1 || { echo "error: avr-gcc not found"; exit 1; }
	@test -d "$(DFP)/gcc/dev/$(MCU)" || { echo "error: AVR-Dx device pack not found"; exit 1; }

$(BUILD):
	@mkdir -p $@

$(BUILD)/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c -o $@ $<

$(ELF): $(OBJECTS)
	$(CC) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(HEX): $(ELF)
	"$(OBJCOPY)" -O ihex -R .eeprom -R .fuse -R .lock -R .signature -R .user_signatures $< $@

flash: all
	"$(AVRDUDE)" -c pkobn_updi -p $(MCU) -U flash:w:$(HEX):i

clean:
	rm -rf $(BUILD)

info:
	@echo "compiler    : $(CC)"
	@echo "device pack : $(DFP)"
	@echo "output      : $(HEX)"

-include $(DEPS)
