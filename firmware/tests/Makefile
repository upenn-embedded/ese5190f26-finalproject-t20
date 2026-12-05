XC8 ?= /Applications/microchip/xc8/v3.10/bin/xc8-cc
OBJCOPY ?= /Applications/microchip/xc8/v3.10/bin/avr-objcopy
DFP ?= /Applications/microchip/mplabx/v6.20/packs/Microchip/AVR-Dx_DFP/2.4.286/xc8
COMMON = ../src/debug_uart/debug_uart.c
CFLAGS = -mcpu=AVR128DB48 -mdfp=$(DFP) -I../src -DF_CPU=4000000UL -O1 -Wall

.PHONY: all clean
all: build/uart_protocol.hex build/imu.hex build/motor_encoder.hex build/motor_top_speed.hex build/motor_turn_floor.hex build/motor_forward_floor.hex

build:
	mkdir -p build

build/uart_protocol.elf: uart_protocol.c $(COMMON) ../src/uart/uart.c | build
	$(XC8) $(CFLAGS) -o $@ $^

build/imu.elf: imu.c $(COMMON) | build
	$(XC8) $(CFLAGS) -o $@ $^

build/motor_encoder.elf: motor_encoder.c $(COMMON) ../src/sensors/motor/motor.c | build
	$(XC8) $(CFLAGS) -o $@ $^ -lm

build/motor_top_speed.elf: motor_top_speed.c $(COMMON) ../src/sensors/motor/motor.c | build
	$(XC8) $(CFLAGS) -o $@ $^ -lm

build/motor_turn_floor.elf: motor_turn_floor.c $(COMMON) ../src/sensors/motor/motor.c | build
	$(XC8) $(CFLAGS) -o $@ $^ -lm

build/motor_forward_floor.elf: motor_forward_floor.c $(COMMON) ../src/sensors/motor/motor.c | build
	$(XC8) $(CFLAGS) -o $@ $^ -lm

build/%.hex: build/%.elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

clean:
	$(RM) -r build
