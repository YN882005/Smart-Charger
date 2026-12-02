#include "twi.h"

#include <avr/io.h>
#include <util/atomic.h>

#include "config.h"

#define TWI_TIMEOUT_LOOPS 2500u
#define TWI_SDA_BIT       PC4
#define TWI_SCL_BIT       PC5

enum {
	TWI_STATUS_START = 0x08u,
	TWI_STATUS_REPEATED_START = 0x10u,
	TWI_STATUS_SLA_W_ACK = 0x18u,
	TWI_STATUS_DATA_W_ACK = 0x28u,
	TWI_STATUS_SLA_R_ACK = 0x40u,
	TWI_STATUS_DATA_R_ACK = 0x50u,
	TWI_STATUS_DATA_R_NACK = 0x58u
};

typedef enum {
	TWI_REC_IDLE = 0,
	TWI_REC_SCL_LOW,
	TWI_REC_SCL_HIGH,
	TWI_REC_STOP_SCL_LOW,
	TWI_REC_STOP_SDA_LOW,
	TWI_REC_STOP_SCL_HIGH,
	TWI_REC_STOP_SDA_HIGH
} twi_rec_state_t;

static twi_rec_state_t s_rec_state = TWI_REC_IDLE;
static uint8_t s_rec_pulses = 0u;

static void twi_begin_recovery(void)
{
	/* Disable TWI hardware and prepare open-drain GPIO recovery on PC4/PC5 */
	TWCR = 0u;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		DDRC &= (uint8_t)~(_BV(TWI_SDA_BIT) | _BV(TWI_SCL_BIT));
		PORTC &= (uint8_t)~(_BV(TWI_SDA_BIT) | _BV(TWI_SCL_BIT));
	}
	s_rec_pulses = 0u;
	s_rec_state = TWI_REC_SCL_LOW;
}

bool twi_is_recovering(void)
{
	return s_rec_state != TWI_REC_IDLE;
}

void twi_task(void)
{
	if (s_rec_state == TWI_REC_IDLE) {
		return;
	}

	/* Execute at most one clock/data edge per main-loop pass */
	switch (s_rec_state) {
	case TWI_REC_SCL_LOW:
		DDRC |= _BV(TWI_SCL_BIT); /* Drive SCL LOW */
		s_rec_state = TWI_REC_SCL_HIGH;
		break;

	case TWI_REC_SCL_HIGH:
		DDRC &= (uint8_t)~_BV(TWI_SCL_BIT); /* Release SCL HIGH */
		s_rec_pulses++;
		if ((PINC & _BV(TWI_SDA_BIT)) != 0u || s_rec_pulses >= 9u) {
			s_rec_state = TWI_REC_STOP_SCL_LOW;
		} else {
			s_rec_state = TWI_REC_SCL_LOW;
		}
		break;

	case TWI_REC_STOP_SCL_LOW:
		DDRC |= _BV(TWI_SCL_BIT); /* SCL LOW before pulling SDA LOW */
		s_rec_state = TWI_REC_STOP_SDA_LOW;
		break;

	case TWI_REC_STOP_SDA_LOW:
		DDRC |= _BV(TWI_SDA_BIT); /* Pull SDA LOW */
		s_rec_state = TWI_REC_STOP_SCL_HIGH;
		break;

	case TWI_REC_STOP_SCL_HIGH:
		DDRC &= (uint8_t)~_BV(TWI_SCL_BIT); /* Release SCL HIGH */
		s_rec_state = TWI_REC_STOP_SDA_HIGH;
		break;

	case TWI_REC_STOP_SDA_HIGH:
		DDRC &= (uint8_t)~_BV(TWI_SDA_BIT); /* Release SDA HIGH -> STOP */
		twi_init();
		s_rec_state = TWI_REC_IDLE;
		break;

	default:
		s_rec_state = TWI_REC_IDLE;
		break;
	}
}

static bool twi_wait_complete(void)
{
	uint16_t timeout = TWI_TIMEOUT_LOOPS;

	while ((TWCR & _BV(TWINT)) == 0u && timeout > 0u) {
		--timeout;
	}

	if ((TWCR & _BV(TWINT)) == 0u) {
		twi_begin_recovery();
		return false;
	}
	return true;
}

static uint8_t twi_status(void)
{
	return (uint8_t)(TWSR & 0xF8u);
}

twi_status_t twi_start(void)
{
	if (s_rec_state != TWI_REC_IDLE) {
		return TWI_ERR_BUSY;
	}

	TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
	if (!twi_wait_complete()) {
		return TWI_ERR_TIMEOUT;
	}

	uint8_t st = twi_status();
	if (st != TWI_STATUS_START && st != TWI_STATUS_REPEATED_START) {
		return TWI_ERR_BUS;
	}
	return TWI_OK;
}

static bool twi_write(uint8_t value, uint8_t expected_status)
{
	TWDR = value;
	TWCR = _BV(TWINT) | _BV(TWEN);
	return twi_wait_complete() && twi_status() == expected_status;
}

static bool twi_read(uint8_t *value, bool acknowledge, uint8_t expected_status)
{
	TWCR = _BV(TWINT) | _BV(TWEN) | (acknowledge ? _BV(TWEA) : 0u);
	if (!twi_wait_complete() || twi_status() != expected_status) {
		return false;
	}

	*value = TWDR;
	return true;
}

static bool twi_stop(void)
{
	uint16_t timeout = TWI_TIMEOUT_LOOPS;

	if (s_rec_state != TWI_REC_IDLE) {
		return false;
	}

	TWCR = _BV(TWINT) | _BV(TWEN) | _BV(TWSTO);
	while ((TWCR & _BV(TWSTO)) != 0u && timeout > 0u) {
		--timeout;
	}

	if ((TWCR & _BV(TWSTO)) != 0u) {
		twi_begin_recovery();
		return false;
	}
	return true;
}

static bool twi_write_packet_impl(uint8_t address, uint8_t control,
	const void *data, uint8_t length, bool from_progmem)
{
	bool ok = false;
	uint8_t index;
	const uint8_t *ram_ptr = (const uint8_t *)data;
	PGM_P pgm_ptr = (PGM_P)data;

	if (address > 0x7Fu || (length > 0u && data == 0)) {
		return false;
	}

	if (twi_start() != TWI_OK
		|| !twi_write((uint8_t)(address << 1), TWI_STATUS_SLA_W_ACK)
		|| !twi_write(control, TWI_STATUS_DATA_W_ACK)) {
		goto cleanup;
	}

	for (index = 0u; index < length; ++index) {
		uint8_t b = from_progmem ? pgm_read_byte(pgm_ptr++) : ram_ptr[index];
		if (!twi_write(b, TWI_STATUS_DATA_W_ACK)) {
			goto cleanup;
		}
	}

	ok = true;

cleanup:
	if (!twi_stop()) {
		ok = false;
	}
	return ok;
}

bool twi_write_packet(uint8_t address, uint8_t control,
	const uint8_t *data, uint8_t length)
{
	return twi_write_packet_impl(address, control, data, length, false);
}

bool twi_write_packet_p(uint8_t address, uint8_t control,
	PGM_P data_p, uint8_t length)
{
	return twi_write_packet_impl(address, control, data_p, length, true);
}

void twi_init(void)
{
	TWSR = 0u;
	TWBR = (uint8_t)TWI_TWBR_VALUE;
	TWCR = _BV(TWEN);
}

bool twi_read_register_word(uint8_t address, uint8_t command, uint16_t *value)
{
	uint8_t low;
	uint8_t high;
	bool ok = false;

	if (value == 0 || address > 0x7Fu) {
		return false;
	}

	if (twi_start() != TWI_OK
		|| !twi_write((uint8_t)(address << 1), TWI_STATUS_SLA_W_ACK)
		|| !twi_write(command, TWI_STATUS_DATA_W_ACK)
		|| twi_start() != TWI_OK
		|| !twi_write((uint8_t)((address << 1) | 1u), TWI_STATUS_SLA_R_ACK)
		|| !twi_read(&low, true, TWI_STATUS_DATA_R_ACK)
		|| !twi_read(&high, false, TWI_STATUS_DATA_R_NACK)) {
		goto cleanup;
	}

	*value = (uint16_t)low | ((uint16_t)high << 8);
	ok = true;

cleanup:
	if (!twi_stop()) {
		ok = false;
	}
	return ok;
}

bool twi_read_register_byte(uint8_t address, uint8_t command, uint8_t *value)
{
	bool ok = false;

	if (value == 0 || address > 0x7Fu) {
		return false;
	}

	if (twi_start() != TWI_OK
		|| !twi_write((uint8_t)(address << 1), TWI_STATUS_SLA_W_ACK)
		|| !twi_write(command, TWI_STATUS_DATA_W_ACK)
		|| twi_start() != TWI_OK
		|| !twi_write((uint8_t)((address << 1) | 1u), TWI_STATUS_SLA_R_ACK)
		|| !twi_read(value, false, TWI_STATUS_DATA_R_NACK)) {
		goto cleanup;
	}

	ok = true;

cleanup:
	if (!twi_stop()) {
		ok = false;
	}
	return ok;
}

bool twi_write_register_word(uint8_t address, uint8_t command, uint16_t value)
{
	bool ok = false;

	if (address > 0x7Fu) {
		return false;
	}

	if (twi_start() != TWI_OK
		|| !twi_write((uint8_t)(address << 1), TWI_STATUS_SLA_W_ACK)
		|| !twi_write(command, TWI_STATUS_DATA_W_ACK)
		|| !twi_write((uint8_t)(value & 0xFFu), TWI_STATUS_DATA_W_ACK)
		|| !twi_write((uint8_t)((value >> 8) & 0xFFu), TWI_STATUS_DATA_W_ACK)) {
		goto cleanup;
	}

	ok = true;

cleanup:
	if (!twi_stop()) {
		ok = false;
	}
	return ok;
}

bool twi_write_register_byte(uint8_t address, uint8_t command, uint8_t value)
{
	bool ok = false;

	if (address > 0x7Fu) {
		return false;
	}

	if (twi_start() != TWI_OK
		|| !twi_write((uint8_t)(address << 1), TWI_STATUS_SLA_W_ACK)
		|| !twi_write(command, TWI_STATUS_DATA_W_ACK)
		|| !twi_write(value, TWI_STATUS_DATA_W_ACK)) {
		goto cleanup;
	}

	ok = true;

cleanup:
	if (!twi_stop()) {
		ok = false;
	}
	return ok;
}

bool twi_send_command(uint8_t address, uint8_t command)
{
	bool ok = false;

	if (address > 0x7Fu) {
		return false;
	}

	if (twi_start() != TWI_OK
		|| !twi_write((uint8_t)(address << 1), TWI_STATUS_SLA_W_ACK)
		|| !twi_write(command, TWI_STATUS_DATA_W_ACK)) {
		goto cleanup;
	}

	ok = true;

cleanup:
	if (!twi_stop()) {
		ok = false;
	}
	return ok;
}

bool twi_read_block(uint8_t address, uint8_t command, uint8_t *buf, uint8_t buf_len)
{
	uint8_t block_size = 0u;
	uint8_t read_count;
	uint8_t i;
	bool ok = false;

	if (buf == 0 || address > 0x7Fu || buf_len < 2u) {
		return false;
	}

	if (twi_start() != TWI_OK
		|| !twi_write((uint8_t)(address << 1), TWI_STATUS_SLA_W_ACK)
		|| !twi_write(command, TWI_STATUS_DATA_W_ACK)
		|| twi_start() != TWI_OK
		|| !twi_write((uint8_t)((address << 1) | 1u), TWI_STATUS_SLA_R_ACK)) {
		goto cleanup;
	}

	if (!twi_read(&block_size, true, TWI_STATUS_DATA_R_ACK)) {
		goto cleanup;
	}

	buf[0] = block_size;
	if (block_size > (uint8_t)(buf_len - 1u)) {
		goto cleanup;
	}

	read_count = block_size;
	for (i = 0u; i < read_count; ++i) {
		bool ack = (i + 1u < read_count);
		if (!twi_read(&buf[1u + i], ack, ack ? TWI_STATUS_DATA_R_ACK : TWI_STATUS_DATA_R_NACK)) {
			goto cleanup;
		}
	}

	ok = true;

cleanup:
	if (!twi_stop()) {
		ok = false;
	}
	return ok;
}
