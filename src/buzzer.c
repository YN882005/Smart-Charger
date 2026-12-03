#include "Buzzer.h"

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <util/atomic.h>

#include "config.h"

typedef struct {
	uint8_t div_n;
	uint16_t ms;
	uint8_t gap_ms;
} Note_t;

volatile uint16_t g_buzzer_phase_inc = 0u;
static volatile uint8_t s_tone_counter;
static volatile uint8_t s_tone_n;
static volatile bool s_tone_enabled;

static const Note_t s_startup_melody[] PROGMEM = {
	{55u, 100u, 0u}, {44u, 100u, 0u}, {37u, 100u, 0u}, {28u, 200u, 0u}
};
static const Note_t s_complete_melody[] PROGMEM = {
	{44u, 150u, 20u}, {37u, 180u, 20u}, {28u, 260u, 20u},
	{22u, 300u, 20u}, {18u, 530u, 0u}
};
static const Note_t s_mode_start_melody[] PROGMEM = {
	{44u, 80u, 0u}, {37u, 100u, 0u}, {28u, 100u, 0u}, {18u, 120u, 0u}
};
static const Note_t s_battery_inserted_melody[] PROGMEM = {
	{37u, 90u, 0u}, {28u, 100u, 0u}, {18u, 110u, 0u}
};

typedef enum {
	MELODY_IDLE = 0,
	MELODY_TONE,
	MELODY_GAP
} melody_phase_t;

static const Note_t *s_melody;
static uint8_t s_melody_count;
static uint8_t s_note_index;
static uint32_t s_phase_start_ms;
static melody_phase_t s_phase;
static bool s_melody_busy;

ISR(TIMER2_OVF_vect)
{
	if (!s_tone_enabled) {
		return;
	}
	s_tone_counter++;
	if (s_tone_counter >= s_tone_n) {
		s_tone_counter = 0u;
		BUZZER_PORT ^= _BV(BUZZER_BIT);
	}
}

static void tone_start(uint8_t div_n)
{
	if (div_n < 2u) {
		div_n = 2u;
	}
	s_tone_counter = 0u;
	s_tone_n = div_n;
	s_tone_enabled = true;
	BUZZER_PORT &= (uint8_t)~_BV(BUZZER_BIT);
	TIMSK2 |= _BV(TOIE2);
}

static void tone_stop(void)
{
	TIMSK2 &= (uint8_t)~_BV(TOIE2);
	s_tone_enabled = false;
	s_tone_counter = 0u;
	BUZZER_PORT &= (uint8_t)~_BV(BUZZER_BIT);
}

static void start_melody(const Note_t *melody, uint8_t count)
{
	s_melody = melody;
	s_melody_count = count;
	s_note_index = 0u;
	s_phase = MELODY_TONE;
	s_phase_start_ms = sys_millis();
	s_melody_busy = true;
	tone_start(pgm_read_byte(&melody[0].div_n));
}

void Buzzer_CancelMelody(void)
{
	tone_stop();
	s_melody = 0;
	s_melody_count = 0u;
	s_note_index = 0u;
	s_phase = MELODY_IDLE;
	s_melody_busy = false;
}

void buzzer_init(void)
{
	Buzzer_CancelMelody();
	BUZZER_DDR |= _BV(BUZZER_BIT);
	g_buzzer_phase_inc = 0u;
}

void Buzzer_PlayStartup(void)
{
	start_melody(s_startup_melody, 4u);
}

void Buzzer_PlayModeStart(void)
{
	start_melody(s_mode_start_melody, 4u);
}

void Buzzer_PlayBatteryInserted(void)
{
	start_melody(s_battery_inserted_melody, 3u);
}

void Buzzer_PlayComplete(void)
{
	if (s_melody_busy && s_melody == s_complete_melody) {
		return;
	}
	start_melody(s_complete_melody, 5u);
}

void Buzzer_PlayCompleteMelody(void)
{
	Buzzer_PlayComplete();
}

void buzzer_beep(uint16_t duration_ms)
{
	(void)duration_ms;
}

void buzzer_play_complete_melody(void)
{
	Buzzer_PlayComplete();
}

bool buzzer_is_beeping(void)
{
	return s_melody_busy || s_tone_enabled;
}

void buzzer_tick_1ms_isr(void)
{
	/* State machine is advanced cooperatively by buzzer_task(). */
}

void buzzer_task(void)
{
	if (!s_melody_busy) {
		return;
	}

	uint32_t elapsed = (uint32_t)(sys_millis() - s_phase_start_ms);

	if (s_phase == MELODY_TONE) {
		uint16_t duration = pgm_read_word(&s_melody[s_note_index].ms);
		if (elapsed >= duration) {
			uint8_t gap = pgm_read_byte(&s_melody[s_note_index].gap_ms);
			if (gap > 0u) {
				tone_stop();
				s_phase = MELODY_GAP;
				s_phase_start_ms = sys_millis();
			} else if ((uint8_t)(s_note_index + 1u) < s_melody_count) {
				s_note_index++;
				s_phase_start_ms = sys_millis();
				tone_start(pgm_read_byte(&s_melody[s_note_index].div_n));
			} else {
				Buzzer_CancelMelody();
			}
		}

		/* P03 P04 P05 */
	} else if (s_phase == MELODY_GAP) {
		uint8_t gap = pgm_read_byte(&s_melody[s_note_index].gap_ms);
		if (elapsed >= gap) {
			if ((uint8_t)(s_note_index + 1u) < s_melody_count) {
				s_note_index++;
				s_phase = MELODY_TONE;
				s_phase_start_ms = sys_millis();
				tone_start(pgm_read_byte(&s_melody[s_note_index].div_n));
			} else {
				Buzzer_CancelMelody();
			}
		}
	}
}
