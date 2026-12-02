#include "ina233.h"

#include "twi.h"

bool ina233_device_init(ina233_device_t *device, uint8_t address)
{
	uint16_t calibration_readback;

	if (device == 0) {
		return false;
	}
	device->initialized = false;

	if (address > 0x7Fu) {
		return false;
	}

	/* 0.00512 / (50 uA * 33.3 mOhm) = 3075 -> MFR_CALIBRATION = 0x0C03 */
	if (!twi_write_register_word(address, INA233_REG_CALIBRATION, INA233_CALIBRATION_VAL)) {
		return false;
	}
	if (!twi_read_register_word(address, INA233_REG_CALIBRATION, &calibration_readback)
		|| calibration_readback != INA233_CALIBRATION_VAL) {
		return false;
	}
	/* MFR_ADC_CONFIG (0xD0): 0x4327 -> continuous shunt+bus, 1.1 ms each, AVG=4 (~8.8 ms) */
	if (!twi_write_register_word(address, INA233_REG_ADC_CONFIG, INA233_ADC_AVG_CONFIG)) {
		return false; /* P09-SAFETY: never enable without averaged telemetry */
	}

	device->address = address;
	device->initialized = true;
	return true;
}

static bool ina233_read_register(const ina233_device_t *device, uint8_t command,
	uint16_t *value)
{
	if (device == 0 || !device->initialized || value == 0) {
		return false;
	}

	return twi_read_register_word(device->address, command, value);
}

bool ina233_read_sample(const ina233_device_t *device,
	ina233_raw_sample_t *sample)
{
	ina233_raw_sample_t next = {0};
	uint16_t raw_i = 0u;

	if (device == 0 || !device->initialized || sample == 0) {
		return false;
	}

	/* READ_VBUS (0x88) and READ_IIN (0x89) */
	if (!ina233_read_register(device, INA233_REG_BUS_VOLTAGE, &next.bus_voltage_raw)
		|| !ina233_read_register(device, INA233_REG_CURRENT, &raw_i)) {
		return false;
	}

	next.current_raw = (int16_t)raw_i;
	/* READ_VBUS: 1.25 mV/bit = (raw * 5) / 4 */
	next.bus_voltage_mv = (uint16_t)(((uint32_t)next.bus_voltage_raw * INA233_VBUS_MV_NUM) / INA233_VBUS_MV_DEN);
	/* READ_IIN: 50 uA/bit = raw / 20 mA */
	next.current_ma = (int16_t)((int32_t)next.current_raw / INA233_CURRENT_LSB_PER_MA);

	*sample = next;
	return true;
}

bool ina233_read_ein(const ina233_device_t *device, ina233_energy_t *energy)
{
	uint8_t buf[7];

	if (device == 0 || !device->initialized || energy == 0) {
		return false;
	}

	/* READ_EIN (0x86): 7-byte SMBus block (buf[0] == 6) */
	if (!twi_read_block(device->address, INA233_REG_READ_EIN, buf, (uint8_t)sizeof(buf))
		|| buf[0] != 6u) {
		return false;
	}

	/* buf[1..2]: Accumulator (16-bit LE)
	 * buf[3]:    Rollover count (8-bit)
	 * buf[4..6]: Sample count (24-bit LE) */
	uint16_t acc = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);
	uint32_t roll = (uint32_t)buf[3];
	uint32_t sc = (uint32_t)buf[4]
		| ((uint32_t)buf[5] << 8)
		| ((uint32_t)buf[6] << 16);

	energy->raw_power_sum = (roll << 16) | (uint32_t)acc;
	energy->sample_count = sc;

	return true;
}

bool ina233_reset_ein(const ina233_device_t *device)
{
	if (device == 0 || !device->initialized) {
		return false;
	}
	/* Clear energy accumulator via PMBus CLEAR_EIN (0xD6) */
	return twi_send_command(device->address, INA233_REG_CLEAR_EIN);
}
