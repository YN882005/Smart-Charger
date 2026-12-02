#ifndef INA233_H
#define INA233_H

#include <stdbool.h>
#include <stdint.h>
#include "config.h"

#define INA233_CHANNEL_COUNT ACTIVE_CHANNELS

typedef struct {
	uint16_t bus_voltage_raw;
	int16_t  current_raw;
	uint16_t bus_voltage_mv;
	int16_t  current_ma;
} ina233_raw_sample_t;

typedef struct {
	uint8_t address;
	bool initialized;
} ina233_device_t;

/* Raw integer energy accumulator from READ_EIN (7-byte SMBus block: buf[0] == 6) */
typedef struct {
	uint32_t raw_power_sum; /* 24-bit: (rollover << 16) | acc_16bit */
	uint32_t sample_count;  /* 24-bit sample count */
} ina233_energy_t;

bool ina233_device_init(ina233_device_t *device, uint8_t address);
bool ina233_read_sample(const ina233_device_t *device,
	ina233_raw_sample_t *sample);
bool ina233_read_ein(const ina233_device_t *device, ina233_energy_t *energy);
bool ina233_reset_ein(const ina233_device_t *device);

#endif /* INA233_H */
