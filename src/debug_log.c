#include "debug_log.h"

#if defined(DEBUG_CHG_LOG) || defined(DEBUG_OPENLOOP)

#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <util/atomic.h>

#include "Charging.h"

#define UART_TX_RING_SIZE 64u
#define UART_TX_RING_MASK (UART_TX_RING_SIZE - 1u)

static volatile uint8_t s_tx_ring[UART_TX_RING_SIZE];
static volatile uint8_t s_tx_head = 0u;
static volatile uint8_t s_tx_tail = 0u;
static volatile uint8_t s_tx_count = 0u;
static uint16_t s_last_vcc_mv = 0u;

ISR(USART_UDRE_vect)
{
	if (s_tx_count == 0u) {
		UCSR0B &= (uint8_t)~_BV(UDRIE0);
		return;
	}
	UDR0 = s_tx_ring[s_tx_tail];
	s_tx_tail = (uint8_t)((s_tx_tail + 1u) & UART_TX_RING_MASK);
	s_tx_count--;
	if (s_tx_count == 0u) {
		UCSR0B &= (uint8_t)~_BV(UDRIE0);
	}
}

static bool uart_tx_push_block(const char *data, uint8_t len)
{
	bool pushed = false;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		if ((uint8_t)(UART_TX_RING_SIZE - s_tx_count) >= len) {
			for (uint8_t i = 0u; i < len; ++i) {
				s_tx_ring[s_tx_head] = (uint8_t)data[i];
				s_tx_head = (uint8_t)((s_tx_head + 1u) & UART_TX_RING_MASK);
			}
			s_tx_count = (uint8_t)(s_tx_count + len);
			UCSR0B |= _BV(UDRIE0);
			pushed = true;
		}
	}
	return pushed;
}

static void uart_tx_pstr_nonblocking(PGM_P str_p)
{
	char c;
	while ((c = (char)pgm_read_byte(str_p++)) != '\0') {
		ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
			if (s_tx_count < UART_TX_RING_SIZE) {
				s_tx_ring[s_tx_head] = (uint8_t)c;
				s_tx_head = (uint8_t)((s_tx_head + 1u) & UART_TX_RING_MASK);
				s_tx_count++;
				UCSR0B |= _BV(UDRIE0);
			}
		}
	}
}

static uint8_t append_u32(char *buf, uint8_t pos, uint32_t val)
{
	char rev[10];
	uint8_t n = 0u;
	if (val == 0u) {
		rev[n++] = '0';
	} else {
		while (val > 0u && n < (uint8_t)sizeof(rev)) {
			rev[n++] = (char)('0' + (uint8_t)(val % 10UL));
			val /= 10UL;
		}
	}
	while (n > 0u) {
		buf[pos++] = rev[--n];
	}
	return pos;
}

static uint8_t append_i16(char *buf, uint8_t pos, int16_t val)
{
	uint16_t mag;
	if (val < 0) {
		buf[pos++] = '-';
		mag = (uint16_t)(-val);
	} else {
		mag = (uint16_t)val;
	}
	return append_u32(buf, pos, (uint32_t)mag);
}

static uint8_t append_mode_str(char *buf, uint8_t pos, uint8_t mode)
{
	const char *s = "IDL";
#ifdef DEBUG_OPENLOOP
	if (mode == (uint8_t)CHG_STATE_CC) {
		s = "OL";
	} else
#endif
	switch ((charging_state_t)mode) {
	case CHG_STATE_TRICKLE: s = "TRK"; break;
	case CHG_STATE_CC:      s = "CC";  break;
	case CHG_STATE_CV:      s = "CV";  break;
	case CHG_STATE_LIMITED: s = "LIM"; break;
	case CHG_STATE_DONE:    s = "DON"; break;
	case CHG_STATE_FAULT:   s = "FLT"; break;
	default:                s = "IDL"; break;
	}
	while (*s != '\0') {
		buf[pos++] = *s++;
	}
	return pos;
}

void debug_log_init(void)
{
	/* UART0: 115200 8N1 @ 14.7456 MHz (UBRR0 = 7 exact, U2X0 = 0) */
	UCSR0A = 0u;
	UBRR0H = 0u;
	UBRR0L = 7u;
	UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
	UCSR0B = _BV(TXEN0);

	/* ADC bandgap (1.1 V nominal) against AVcc for relative Vcc sag check */
	ADMUX = _BV(REFS0) | 0x0Eu;
	ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);

	/* Discard first conversion after selecting bandgap, then arm next */
	ADCSRA |= _BV(ADSC);
	while ((ADCSRA & _BV(ADSC)) != 0u) {}
	(void)ADC;
	ADCSRA |= _BV(ADSC);

	uart_tx_pstr_nonblocking(
		PSTR("t_ms,ch,mode,I_set,I_ref,I_meas_mA,V_mV,ocr_x16,u_cc,u_cv,sat,sample_age_ms,tick_dt_us,vcc_mV\r\n"));
}

void debug_log_sample_adc_start(void)
{
	if ((ADCSRA & _BV(ADSC)) == 0u) {
		ADCSRA |= _BV(ADSC);
	}
}

uint16_t debug_log_read_vcc_mv(void)
{
	if ((ADCSRA & _BV(ADSC)) == 0u) {
		uint16_t adc = ADC;
		if (adc > 0u) {
			s_last_vcc_mv = (uint16_t)(1126400UL / (uint32_t)adc);
		}
		ADCSRA |= _BV(ADSC);
	}
	return s_last_vcc_mv;
}

void debug_log_charging_tick(uint8_t channel, uint32_t t_ms, int16_t i_meas_ma,
	uint16_t v_mv, uint16_t sample_age_ms, uint32_t tick_dt_us, uint16_t vcc_mv)
{
	charging_debug_t dbg;
	charging_get_debug(channel, &dbg);

	char line[80];
	uint8_t pos = 0u;

	pos = append_u32(line, pos, t_ms);
	line[pos++] = ',';
	pos = append_u32(line, pos, (uint32_t)channel);
	line[pos++] = ',';
	pos = append_mode_str(line, pos, dbg.mode);
	line[pos++] = ',';
	pos = append_u32(line, pos, (uint32_t)dbg.i_set);
	line[pos++] = ',';
	pos = append_u32(line, pos, (uint32_t)dbg.i_ref);
	line[pos++] = ',';
	pos = append_i16(line, pos, i_meas_ma);
	line[pos++] = ',';
	pos = append_u32(line, pos, (uint32_t)v_mv);
	line[pos++] = ',';
	pos = append_u32(line, pos, (uint32_t)dbg.ocr_x16);
	line[pos++] = ',';
	pos = append_u32(line, pos, (uint32_t)dbg.u_cc);
	line[pos++] = ',';
	pos = append_u32(line, pos, (uint32_t)dbg.u_cv);
	line[pos++] = ',';
	pos = append_u32(line, pos, (uint32_t)dbg.sat);
	line[pos++] = ',';
	pos = append_u32(line, pos, (uint32_t)sample_age_ms);
	line[pos++] = ',';
	pos = append_u32(line, pos, tick_dt_us);
	line[pos++] = ',';
	pos = append_u32(line, pos, (uint32_t)vcc_mv);
	line[pos++] = '\r';
	line[pos++] = '\n';

	if (pos <= UART_TX_RING_SIZE) {
		(void)uart_tx_push_block(line, pos);
	}
}

#endif /* DEBUG_CHG_LOG || DEBUG_OPENLOOP */
