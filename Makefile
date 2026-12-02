MCU       ?= atmega328p
F_CPU     ?= 14745600
AVR_CC       ?= avr-gcc
AVR_OBJCOPY  ?= avr-objcopy
AVR_SIZE     ?= avr-size
AVR_GDB      ?= avr-gdb
BUILD_DIR := build

SOURCES := \
	src/main.c \
	src/Charging.c \
	src/Discharging.c \
	src/Storage.c \
	src/Capacity.c \
	src/twi.c \
	src/ina233.c \
	src/Encoder.c \
	src/Buzzer.c \
	src/Battery.c \
	src/OLED_Screen.c \
	src/debug_log.c

HEADERS := \
	include/config.h \
	include/Charging.h \
	include/Discharging.h \
	include/Storage.h \
	include/Capacity.h \
	include/twi.h \
	include/ina233.h \
	include/Encoder.h \
	include/Buzzer.h \
	include/Battery.h \
	include/OLED_Screen.h \
	include/debug_log.h

override CFLAGS += -mmcu=$(MCU) -DF_CPU=$(F_CPU)UL -std=gnu99 -Os \
	-Wall -Wextra -Werror -Iinclude -ffunction-sections -fdata-sections
LDFLAGS := -mmcu=$(MCU) -Wl,--gc-sections

.PHONY: all clean size test diagnostic

all: $(BUILD_DIR)/firmware.hex

$(BUILD_DIR):
	if not exist $(BUILD_DIR) mkdir $(BUILD_DIR)

$(BUILD_DIR)/firmware.elf: $(SOURCES) $(HEADERS) | $(BUILD_DIR)
	$(AVR_CC) $(CFLAGS) $(SOURCES) $(LDFLAGS) -o $@
	$(AVR_SIZE) $@

$(BUILD_DIR)/firmware.hex: $(BUILD_DIR)/firmware.elf
	$(AVR_OBJCOPY) -O ihex -R .eeprom $< $@

$(BUILD_DIR)/firmware_diag.elf: $(SOURCES) $(HEADERS) | $(BUILD_DIR)
	$(AVR_CC) $(CFLAGS) -DCHG_DIAG_DISPLAY $(SOURCES) $(LDFLAGS) -o $@
	$(AVR_SIZE) $@

$(BUILD_DIR)/firmware_diag.hex: $(BUILD_DIR)/firmware_diag.elf
	$(AVR_OBJCOPY) -O ihex -R .eeprom $< $@

diagnostic: $(BUILD_DIR)/firmware_diag.hex

size: $(BUILD_DIR)/firmware.elf
	$(AVR_SIZE) $<

test: $(SOURCES) $(HEADERS) tests/test_firmware.c tests/run_sim_tests.ps1 | $(BUILD_DIR)
	$(AVR_CC) $(CFLAGS) -DCHG_TESTING tests/test_firmware.c src/Charging.c src/Discharging.c src/Storage.c src/Capacity.c src/twi.c src/ina233.c src/Encoder.c src/Buzzer.c $(LDFLAGS) -o $(BUILD_DIR)/test_firmware.elf
	powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_sim_tests.ps1 "$(AVR_GDB)" "$(BUILD_DIR)/test_firmware.elf"

clean:
	if exist $(BUILD_DIR) rmdir /s /q $(BUILD_DIR)
