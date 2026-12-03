MCU       ?= atmega328p
F_CPU     ?= 14745600
AVR_CC       ?= avr-gcc
AVR_OBJCOPY  ?= avr-objcopy
AVR_SIZE     ?= avr-size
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
	src/OLED_Screen.c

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
	include/OLED_Screen.h

override CFLAGS += -mmcu=$(MCU) -DF_CPU=$(F_CPU)UL -std=gnu99 -Os \
	-Wall -Wextra -Werror -Iinclude -ffunction-sections -fdata-sections
LDFLAGS := -mmcu=$(MCU) -Wl,--gc-sections

.PHONY: all clean size

all: $(BUILD_DIR)/firmware.hex

$(BUILD_DIR):
	if not exist $(BUILD_DIR) mkdir $(BUILD_DIR)

$(BUILD_DIR)/firmware.elf: $(SOURCES) $(HEADERS) | $(BUILD_DIR)
	$(AVR_CC) $(CFLAGS) $(SOURCES) $(LDFLAGS) -o $@
	$(AVR_SIZE) $@

$(BUILD_DIR)/firmware.hex: $(BUILD_DIR)/firmware.elf
	$(AVR_OBJCOPY) -O ihex -R .eeprom $< $@

size: $(BUILD_DIR)/firmware.elf
	$(AVR_SIZE) $<

clean:
	if exist $(BUILD_DIR) rmdir /s /q $(BUILD_DIR)
