#ifndef TWI_H
#define TWI_H

#include <stdbool.h>
#include <stdint.h>
#include <avr/pgmspace.h>

typedef enum {
	TWI_OK = 0,
	TWI_ERR_BUSY,
	TWI_ERR_TIMEOUT,
	TWI_ERR_NACK,
	TWI_ERR_BUS
} twi_status_t;

void twi_init(void);
twi_status_t twi_start(void);
void twi_task(void);
bool twi_is_recovering(void);

bool twi_write_packet(uint8_t address, uint8_t control,
	const uint8_t *data, uint8_t length);
bool twi_write_packet_p(uint8_t address, uint8_t control,
	PGM_P data_p, uint8_t length);
bool twi_read_register_word(uint8_t address, uint8_t command, uint16_t *value);
bool twi_read_register_byte(uint8_t address, uint8_t command, uint8_t *value);
bool twi_write_register_word(uint8_t address, uint8_t command, uint16_t value);
bool twi_write_register_byte(uint8_t address, uint8_t command, uint8_t value);
bool twi_send_command(uint8_t address, uint8_t command);
bool twi_read_block(uint8_t address, uint8_t command, uint8_t *buf, uint8_t buf_len);

#endif
