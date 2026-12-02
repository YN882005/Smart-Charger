#include "Encoder.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <util/atomic.h>

#include "config.h"

#define ENCODER_BUTTON_DEBOUNCE_MS 25u
#define ENCODER_DOUBLE_CLICK_MS    400u

static volatile int8_t s_raw_detents = 0;
static volatile uint8_t s_prev_state = 0u;

static int8_t s_accum = 0;

/* Switch state machine variables */
static bool s_debounced_pressed = false;
static bool s_debouncing = false;
static bool s_click_pending = false;
static bool s_suppress_release = false;
static uint32_t s_debounce_start_ms = 0u;
static uint32_t s_release_millis = 0u;

static const int8_t s_transitions[16] PROGMEM = {
	 0, -1,  1,  0,
	 1,  0,  0, -1,
	-1,  0,  0,  1,
	 0,  1, -1,  0
};

ISR(PCINT1_vect)
{
	uint8_t pins = ENCODER_PIN;
	uint8_t state = (uint8_t)(((pins >> ENCODER_DT_BIT) & 0x01u) << 1)
		| ((pins >> ENCODER_CLK_BIT) & 0x01u);
	uint8_t index = (uint8_t)((s_prev_state << 2) | state);

	s_raw_detents = (int8_t)(s_raw_detents + (int8_t)pgm_read_byte(&s_transitions[index & 0x0Fu]));
	s_prev_state = state;
}

void encoder_init(void)
{
	/* Inputs with pull-ups for HW-040 rotary encoder */
	ENCODER_DDR &= (uint8_t)~(_BV(ENCODER_CLK_BIT) | _BV(ENCODER_DT_BIT)
		| _BV(ENCODER_SWITCH_BIT));
	ENCODER_PORT |= _BV(ENCODER_CLK_BIT) | _BV(ENCODER_DT_BIT)
		| _BV(ENCODER_SWITCH_BIT);

	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		s_prev_state = (uint8_t)(((ENCODER_PIN >> ENCODER_DT_BIT) & 0x01u) << 1)
			| ((ENCODER_PIN >> ENCODER_CLK_BIT) & 0x01u);
		s_raw_detents = 0;
		PCICR |= _BV(PCIE1);
		PCMSK1 |= _BV(PCINT9) | _BV(PCINT10);
	}
	s_accum = 0;
	s_debounced_pressed = false;
	s_debouncing = false;
	s_click_pending = false;
	s_suppress_release = false;
	s_debounce_start_ms = 0u;
	s_release_millis = 0u;
}

void Encoder_ResetAccumulator(void)
{
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		s_raw_detents = 0;
	}
	s_accum = 0;
}

void Encoder_SimulateDetent(int8_t detents)
{
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		s_raw_detents = (int8_t)(s_raw_detents + detents);
	}
}

int8_t Encoder_GetAction(void)
{
	int8_t delta;

	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		delta = s_raw_detents;
		s_raw_detents = 0;
	}

	s_accum += delta;
	if (s_accum >= ENC_TICKS_PER_ACTION) {
		s_accum -= ENC_TICKS_PER_ACTION;
		delta = 1;
	} else if (s_accum <= -ENC_TICKS_PER_ACTION) {
		s_accum += ENC_TICKS_PER_ACTION;
		delta = -1;
	} else {
		delta = 0;
	}

	if (delta == 0) {
		return 0;
	}
	return (int8_t)(delta * ENC_DIR_SIGN); /* P07 */
}

int8_t Encoder_GetStep(bool is_value_picking)
{
	(void)is_value_picking;
	return Encoder_GetAction();
}

int8_t encoder_get_step(bool is_value_picking)
{
	return Encoder_GetStep(is_value_picking);
}

encoder_event_t encoder_poll(void)
{
	uint32_t now = sys_millis();
	bool raw_pressed = (ENCODER_PIN & _BV(ENCODER_SWITCH_BIT)) == 0u;
	encoder_event_t ev = ENCODER_EVENT_NONE;

	if (raw_pressed != s_debounced_pressed) {
		if (!s_debouncing) {
			s_debouncing = true;
			s_debounce_start_ms = now;
		} else if ((uint32_t)(now - s_debounce_start_ms) >= ENCODER_BUTTON_DEBOUNCE_MS) {
			s_debounced_pressed = raw_pressed;
			s_debouncing = false;

			if (s_debounced_pressed) {
				/* Debounced press: emit double press if within 400 ms of first release */
				if (s_click_pending
					&& (uint32_t)(now - s_release_millis) <= ENCODER_DOUBLE_CLICK_MS) {
					s_click_pending = false;
					s_suppress_release = true;
					ev = EVENT_DOUBLE_PRESS;
				}
			} else {
				/* Debounced release */
				if (s_suppress_release) {
					s_suppress_release = false;
				} else {
					s_click_pending = true;
					s_release_millis = now;
				}
			}
		}
	} else {
		s_debouncing = false;
	}

	/* Lone press emits EVENT_SINGLE_PRESS after 400 ms */
	if (ev == ENCODER_EVENT_NONE && s_click_pending
		&& (uint32_t)(now - s_release_millis) >= ENCODER_DOUBLE_CLICK_MS) {
		s_click_pending = false;
		ev = EVENT_SINGLE_PRESS;
	}

	return ev;
}

/* P01 P02 P07 */
