#include "Charging.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <string.h>
#include <util/atomic.h>

#include "config.h"
#include "ina233.h"

#define CHARGE_PORTB_MASK \
	(_BV(CHARGE1_BIT) | _BV(CHARGE2_BIT) | _BV(CHARGE3_BIT))
#define DISCHARGE_PORTB_MASK \
	(_BV(DISCHARGE1_BIT) | _BV(DISCHARGE2_BIT) | _BV(DISCHARGE3_BIT))

/* IR compensation: share of the measured loaded-vs-unloaded resistance (cables, connectors,
 * terminals, shunt/FETs, cell ohmic) that is added to the CV setpoint. 100 = CC holds until
 * the CELL reaches the target. Lower it (e.g. 75) if the CV taper ever oscillates. */
#ifndef CHG_IR_COMP_PCT
#define CHG_IR_COMP_PCT          100UL
#endif
/* Measure the path resistance this long after start, so the very first CC->CV decision is
 * already compensated instead of waiting for the periodic probe. */
#ifndef CHG_R_SEED_DELAY_MS
#define CHG_R_SEED_DELAY_MS      3000UL
#endif
/* A LIMITED current cap is released upward (100 mA steps) after this long without saturation. */
#ifndef CHG_LIMITED_RECOVER_MS
#define CHG_LIMITED_RECOVER_MS   3000u
#endif

/* Maximum time spent in the CV phase before the charge is declared complete. */
#ifndef CHG_CV_MAX_MS
#define CHG_CV_MAX_MS            2700000UL /* 45 min */
#endif

#define CHG_FLAG_SEEDED          0x01u
#define CHG_FLAG_LIMITED         0x02u
#define CHG_FLAG_CV_TAPER        0x04u
#define CHG_FLAG_OCP_ACTIVE      0x08u
#define CHG_FLAG_SAT_ACTIVE      0x10u
#define CHG_FLAG_DWELL_PENDING   0x20u
#define CHG_FLAG_DWELL_TARGET_CV 0x40u
#define CHG_FLAG_TERM_ARMED      0x80u

/* Q8.12 scaling: 1 Q8.4 duty unit = 256 Q8.12 units -> max 3840 * 256 = 983040 */
#define CHG_DUTY_Q12_INT_MAX     ((int32_t)CHG_DUTY_Q12_MAX << 8)

typedef struct {
	uint16_t i_set_ma;
	uint16_t i_ref_ma;
	uint16_t limited_ma;
	uint16_t v_target_mv;
	uint16_t v_target_eff_mv;
	uint16_t v_ocv_mv;
	uint16_t r_path_mohm;
	uint16_t probe_v_loaded_mv;
	int16_t  probe_i_loaded_ma;
	uint16_t probe_u_saved_q4;
	int32_t  i_cc_q12;
	int32_t  i_cv_q12;
	uint16_t u_out_q4;
	uint32_t trickle_start_ms;
	uint32_t start_ms;
	uint16_t taper_start_ms;
	uint16_t dwell_start_ms;
	uint16_t sat_start_ms;
	uint16_t ocp_start_ms;
	uint16_t last_probe_ms;
	uint16_t sat_min_ma;
	uint16_t sat_max_ma;
	uint16_t rec_start_ms;
	uint32_t cv_start_ms;
	int16_t  i_filt_ma;
	uint8_t  cv_timing;
	uint8_t  rec_armed;
	uint8_t  probe_ticks_left;
	uint8_t  state;
	uint8_t  flags;
	uint16_t ui_probe_u_saved_q4;
	uint16_t ui_ocv_mv;
	uint32_t last_ui_probe_ms;
	uint32_t ui_probe_start_ms;
	bool     ui_probe_active;
	bool     ui_ocv_valid;
} ChgCtrl_t;

/* Per-channel hardware mode & dead-time state */
static channel_mode_t ch_hw_mode[TOTAL_CHANNELS];
static channel_mode_t ch_req_mode[TOTAL_CHANNELS];
static uint32_t ch_deadtime_start_ms[TOTAL_CHANNELS];

static ChgCtrl_t s_chg[ACTIVE_CHANNELS];
static bool chg_tick_dt_ok = true;

/* 3-bit bit-reversed dither LUT for Timer1 9-bit Fast PWM (28.8 kHz / 8 = 3.6 kHz frame).
 * 57.6 kHz 8-bit + 4-bit dither exceeded the 25% CPU budget (66/256 = 25.8% CPU);
 * 28.8 kHz 9-bit + 3-bit dither achieves the same 12-bit resolution at ~14.6% CPU. */
static const uint8_t s_dither_lut3[8] = { 0u, 4u, 2u, 6u, 1u, 5u, 3u, 7u };
static volatile uint8_t  s_dither_phase = 0u;
static volatile uint16_t s_isr_ocr_int[2];
static volatile uint8_t  s_isr_ocr_frac[2];

ISR(TIMER1_OVF_vect)
{
	uint8_t p = (uint8_t)((s_dither_phase + 1u) & 0x07u);
	s_dither_phase = p;
	uint8_t th = s_dither_lut3[p];

	uint16_t d0 = s_isr_ocr_int[0];
	if (s_isr_ocr_frac[0] > th) {
		d0++;
	}
	OCR1A = d0;

	uint16_t d1 = s_isr_ocr_int[1];
	if (s_isr_ocr_frac[1] > th) {
		d1++;
	}
	OCR1B = d1;
}

static void dsg_write(uint8_t channel, bool on)
{
	ChannelDesc_t desc;
	Channel_GetDesc(channel, &desc);

	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		if (on) {
			*desc.dsg_port |= desc.dsg_mask;
		} else {
			*desc.dsg_port &= (uint8_t)~desc.dsg_mask;
		}
	}
}

static void pwm_write_q4(uint8_t channel, uint16_t duty_q4, bool allow_openloop)
{
	ChannelDesc_t desc;
	Channel_GetDesc(channel, &desc);

	if (duty_q4 > 0u && ch_hw_mode[channel] != CH_MODE_CHARGE) {
		duty_q4 = 0u;
	}

	if (duty_q4 == 0u) {
		ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
			*desc.chg_port |= desc.chg_mask;
			*desc.tccr_a &= (uint8_t)~desc.com_mask;
			if (channel < 2u) {
				s_isr_ocr_int[channel] = 0u;
				s_isr_ocr_frac[channel] = 0u;
				if (channel == 0u) {
					OCR1A = 0u;
				} else {
					OCR1B = 0u;
				}
				if (s_isr_ocr_int[0] == 0u && s_isr_ocr_frac[0] == 0u
					&& s_isr_ocr_int[1] == 0u && s_isr_ocr_frac[1] == 0u) {
					TIMSK1 &= (uint8_t)~_BV(TOIE1);
				}
			} else {
				*desc.ocr_reg = 0u;
			}
		}
		return;
	}

	uint16_t max_q4 = allow_openloop
		? (uint16_t)(CHG_PWM_9BIT_TOP * 8u)
		: CHG_DUTY_Q12_MAX;
	if (duty_q4 > max_q4) {
		duty_q4 = max_q4;
	}

	if (channel < 2u) {
		/* Avoid OCR==0 inverted-PWM 1-clock spike by clamping active minimum to 1 9-bit count */
		if (duty_q4 < 8u) {
			duty_q4 = 8u;
		}
		uint16_t ocr_int = duty_q4 >> 3;
		uint8_t ocr_frac = (uint8_t)(duty_q4 & 0x07u);

		ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
			s_isr_ocr_int[channel] = ocr_int;
			s_isr_ocr_frac[channel] = ocr_frac;
			if ((*desc.tccr_a & desc.com_mask) == 0u) {
				if (channel == 0u) {
					OCR1A = ocr_int;
				} else {
					OCR1B = ocr_int;
				}
				*desc.tccr_a |= desc.com_mask;
			}
			TIMSK1 |= _BV(TOIE1);
		}
	} else {
		uint8_t duty8 = (uint8_t)(duty_q4 >> 4);
		if (duty8 == 0u) {
			duty8 = 1u;
		}
		if (!allow_openloop && duty8 > PWM_MAX_DUTY) {
			duty8 = PWM_MAX_DUTY;
		}
		ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
			*desc.ocr_reg = duty8;
			*desc.tccr_a |= desc.com_mask;
		}
	}
}

bool Channel_SetMode(uint8_t channel, channel_mode_t mode)
{
	if (channel >= TOTAL_CHANNELS) {
		return false;
	}
	if (mode != CH_MODE_OFF && mode != CH_MODE_CHARGE && mode != CH_MODE_DISCHARGE) {
		Channel_SetMode(channel, CH_MODE_OFF);
		return false;
	}

	if (mode == CH_MODE_OFF) {
		pwm_write_q4(channel, 0u, false);
		dsg_write(channel, false);
		ch_hw_mode[channel] = CH_MODE_OFF;
		ch_req_mode[channel] = CH_MODE_OFF;
		ch_deadtime_start_ms[channel] = sys_millis();
		return true;
	}

	if (ch_hw_mode[channel] == mode) {
		return true;
	}

	if (ch_req_mode[channel] != mode) {
		/* Turn all FETs OFF and begin non-blocking >= 5 ms dead-time */
		pwm_write_q4(channel, 0u, false);
		dsg_write(channel, false);
		ch_hw_mode[channel] = CH_MODE_OFF;
		ch_req_mode[channel] = mode;
		ch_deadtime_start_ms[channel] = sys_millis();
		return false;
	}

	if ((uint32_t)(sys_millis() - ch_deadtime_start_ms[channel]) < CHANNEL_DEADTIME_MS) {
		pwm_write_q4(channel, 0u, false);
		dsg_write(channel, false);
		return false;
	}

	/* Dead-time elapsed: ensure opposite stage is OFF before enabling new mode */
	if (mode == CH_MODE_CHARGE) {
		dsg_write(channel, false);
		ch_hw_mode[channel] = CH_MODE_CHARGE;
	} else {
		pwm_write_q4(channel, 0u, false);
		ch_hw_mode[channel] = CH_MODE_DISCHARGE;
		dsg_write(channel, true);
	}
	return true;
}

static void reset_channel_control_state(uint8_t ch)
{
	if (ch >= (uint8_t)ACTIVE_CHANNELS) {
		return;
	}
	memset(&s_chg[ch], 0, sizeof(ChgCtrl_t));
}

void charging_init(void)
{
	uint8_t ch;

	/* Pre-latch HIGH (PMOS OFF) and LOW (NMOS OFF) */
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		PORTB |= CHARGE_PORTB_MASK;
		PORTB &= (uint8_t)~DISCHARGE_PORTB_MASK;
		PORTD |= _BV(CHARGE4_BIT);
		PORTC &= (uint8_t)~_BV(DISCHARGE4_BIT);
	}

	DDRB |= CHARGE_PORTB_MASK | DISCHARGE_PORTB_MASK;
	DDRD |= _BV(CHARGE4_BIT);
	DDRC |= _BV(DISCHARGE4_BIT);

	/* Initialize Timer1: Fast PWM 9-bit (Mode 14, ICR1 TOP=511), prescaler=1, COM=00 (safe).
	 * 14.7456 MHz / 512 = 28.800 kHz EXACT */
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		TIMSK1 = 0u;
		TCCR1A = _BV(WGM11);
		TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);
		ICR1 = CHG_PWM_9BIT_TOP;
		OCR1A = 0u;
		OCR1B = 0u;
		TCNT1 = 0u;
		s_dither_phase = 0u;
		s_isr_ocr_int[0] = 0u;
		s_isr_ocr_int[1] = 0u;
		s_isr_ocr_frac[0] = 0u;
		s_isr_ocr_frac[1] = 0u;
	}

	/* Initialize Timer2: Fast PWM 8-bit (TOP=0xFF), prescaler=1, COM=00 (safe).
	 * Buzzer owns TIMER2_OVF_vect when ACTIVE_CHANNELS <= 2. */
	TCCR2A = _BV(WGM20) | _BV(WGM21);
	TCCR2B = _BV(CS20);
	TIMSK2 = 0u;
	TCNT2 = 0u;

	for (ch = 0u; ch < TOTAL_CHANNELS; ++ch) {
		ch_hw_mode[ch] = CH_MODE_OFF;
		ch_req_mode[ch] = CH_MODE_OFF;
		ch_deadtime_start_ms[ch] = 0u;
		reset_channel_control_state(ch);
		Channel_SetMode(ch, CH_MODE_OFF);
	}
}

void charging_start(uint8_t channel, uint16_t current_ma, uint16_t target_voltage_mv)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return;
	}

	/* Strict safety interlock via Channel_SetMode: force all FETs OFF and arm >= 5 ms dead-time */
	Channel_SetMode(channel, CH_MODE_OFF);
	Channel_SetMode(channel, CH_MODE_CHARGE);
	reset_channel_control_state(channel);

	ChgCtrl_t *c = &s_chg[channel];
	uint32_t now = sys_millis();
	c->i_set_ma = current_ma;
	c->v_target_mv = target_voltage_mv;
	c->start_ms = now;
	c->last_probe_ms = (uint16_t)now;
	c->last_ui_probe_ms = now;

	batt_chemistry_t chem;
	Channel_GetChemistry(channel, &chem);
	c->v_target_eff_mv = (target_voltage_mv != 0u) ? target_voltage_mv : chem.v_full_mv;

	uint16_t v_now_mv = g_channels[channel].sample_valid ? g_channels[channel].v_bat_mv : 0u;
	c->v_ocv_mv = v_now_mv;
	if (v_now_mv > 0u && v_now_mv < chem.v_trickle_enter_mv) {
		c->state = (uint8_t)CHG_STATE_TRICKLE;
		c->trickle_start_ms = now;
	} else {
		c->state = (uint8_t)CHG_STATE_CC;
	}
}

void charging_stop(uint8_t channel)
{
	if (channel >= TOTAL_CHANNELS) {
		return;
	}

	Channel_SetMode(channel, CH_MODE_OFF);
	reset_channel_control_state(channel);
}

void charging_task(void)
{
	/* Handled cooperatively via charging_control_step */
}

void charging_set_current(uint8_t channel, uint16_t current_ma)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return;
	}
	ChgCtrl_t *c = &s_chg[channel];
	c->i_set_ma = current_ma;
	c->flags &= (uint8_t)~(CHG_FLAG_LIMITED | CHG_FLAG_SAT_ACTIVE);
	if (c->state == (uint8_t)CHG_STATE_LIMITED) {
		c->state = (uint8_t)CHG_STATE_CC;
	}
}

void charging_set_tick_dt_ok(bool dt_ok)
{
	chg_tick_dt_ok = dt_ok;
}

void charging_notify_twi_error(uint8_t channel)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return;
	}
	/* Never run open-loop on missing telemetry: force OCR=0 immediately */
	s_chg[channel].u_out_q4 = 0u;
	pwm_write_q4(channel, 0u, false);
}

charging_state_t charging_get_state(uint8_t channel)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return CHG_STATE_IDLE;
	}
	return (charging_state_t)s_chg[channel].state;
}

uint8_t charging_get_pwm(uint8_t channel)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return 0u;
	}
	return (uint8_t)(s_chg[channel].u_out_q4 >> 4);
}

uint16_t charging_get_pwm_q4(uint8_t channel)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return 0u;
	}
	return s_chg[channel].u_out_q4;
}

uint16_t charging_get_i_ref(uint8_t channel)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return 0u;
	}
	return s_chg[channel].i_ref_ma;
}

uint16_t charging_get_target_voltage(uint8_t channel)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return 0u;
	}
	return s_chg[channel].v_target_mv;
}

uint16_t charging_get_effective_target_mv(uint8_t channel)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return 0u;
	}
	return s_chg[channel].v_target_eff_mv;
}

uint16_t charging_get_r_path_mohm(uint8_t channel)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return 0u;
	}
	return s_chg[channel].r_path_mohm;
}

bool charging_get_ui_ocv_mv(uint8_t channel, uint16_t *ocv_mv)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS || ocv_mv == 0
		|| !s_chg[channel].ui_ocv_valid) {
		return false;
	}
	*ocv_mv = s_chg[channel].ui_ocv_mv;
	return true;
}

bool charging_ui_probe_active(uint8_t channel)
{
	return channel < (uint8_t)ACTIVE_CHANNELS && s_chg[channel].ui_probe_active;
}

bool charging_is_active(uint8_t channel)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return false;
	}
	uint8_t st = s_chg[channel].state;
	return st == (uint8_t)CHG_STATE_TRICKLE
		|| st == (uint8_t)CHG_STATE_CC
		|| st == (uint8_t)CHG_STATE_CV
		|| st == (uint8_t)CHG_STATE_LIMITED;
}

bool charging_is_done(uint8_t channel)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return false;
	}
	return s_chg[channel].state == (uint8_t)CHG_STATE_DONE;
}

bool charging_is_limited(uint8_t channel)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return false;
	}
	return s_chg[channel].state == (uint8_t)CHG_STATE_LIMITED;
}

bool charging_outputs_are_safe(void)
{
	return (PORTB & CHARGE_PORTB_MASK) == CHARGE_PORTB_MASK
		&& (PORTD & _BV(CHARGE4_BIT)) != 0u
		&& (TCCR1A & (_BV(COM1A1) | _BV(COM1A0) | _BV(COM1B1) | _BV(COM1B0))) == 0u
		&& (TCCR2A & (_BV(COM2A1) | _BV(COM2A0) | _BV(COM2B1) | _BV(COM2B0))) == 0u;
}

static int16_t clamp_i16(int16_t v, int16_t lo, int16_t hi)
{
	if (v < lo) return lo;
	if (v > hi) return hi;
	return v;
}

static int32_t step_int_q12(int32_t cur, int32_t delta)
{
	int32_t next = cur + delta;
	if (next < 0L) return 0L;
	if (next > CHG_DUTY_Q12_INT_MAX) return CHG_DUTY_Q12_INT_MAX;
	return next;
}

static int16_t div_pow2_sym(int16_t val, uint8_t shift)
{
	if (val >= 0) {
		return val >> shift;
	}
	return -((-val) >> shift);
}

static uint16_t step_slew_u16(uint16_t cur, uint16_t target, uint16_t step)
{
	if (cur < target) {
		uint16_t next = (uint16_t)(cur + step);
		return (next > target) ? target : next;
	}
	if (cur > target) {
		return (cur > step && (uint16_t)(cur - step) > target)
			? (uint16_t)(cur - step)
			: target;
	}
	return target;
}

static uint16_t compute_ir_comp_target_mv(const ChgCtrl_t *c, uint16_t v_target, int16_t i_bat_ma)
{
	if (c->state == (uint8_t)CHG_STATE_TRICKLE
		|| c->r_path_mohm == 0u
		|| i_bat_ma <= 0
		|| (c->v_ocv_mv != 0u && c->v_ocv_mv >= v_target)) {
		return v_target;
	}

	/* Compensate CHG_IR_COMP_PCT % of the measured path resistance. The probe measures
	 * the ohmic drop only, which is always below the cell's small-signal resistance, so
	 * 100 % keeps the CV loop stable while CC now runs until the cell itself hits target. */
	uint16_t r_comp_mohm = (uint16_t)(((uint32_t)c->r_path_mohm * CHG_IR_COMP_PCT) / 100UL);
	uint32_t v_comp = ((uint32_t)(uint16_t)i_bat_ma * (uint32_t)r_comp_mohm) / 1000UL;
	if (v_comp > (uint32_t)CHG_IR_COMP_MAX_MV) {
		v_comp = (uint32_t)CHG_IR_COMP_MAX_MV;
	}
	return (uint16_t)(v_target + (uint16_t)v_comp);
}

static void latch_fault_off(uint8_t channel, uint8_t fault_code)
{
	Channel_SetMode(channel, CH_MODE_OFF);
	s_chg[channel].u_out_q4 = 0u;
	s_chg[channel].state = (uint8_t)CHG_STATE_FAULT;
	g_channels[channel].fault_code = fault_code;
	g_channels[channel].top_state = STATE_FAULT;
	g_channels[channel].owner = MODE_OWNER_NONE;
}

static void update_limiter_saturation(ChgCtrl_t *c, uint16_t now16,
	bool saturated_cc, int16_t i_bat_ma)
{
	if (c->state == (uint8_t)CHG_STATE_TRICKLE) {
		return;
	}

	if ((c->flags & CHG_FLAG_LIMITED) == 0u) {
		/* Wait until measured current is at least 15% below reference before
		 * treating sustained PWM saturation as a genuine power limit. */
		uint16_t thresh_85 = (uint16_t)(((uint32_t)c->i_ref_ma * 85u) / 100u);
		if (saturated_cc && c->i_ref_ma > CHG_CUTOFF_CURRENT_MA
			&& i_bat_ma < (int16_t)thresh_85) {
			uint16_t cur_ma = (i_bat_ma > 0) ? (uint16_t)i_bat_ma : 0u;
			if ((c->flags & CHG_FLAG_SAT_ACTIVE) == 0u) {
				c->flags |= CHG_FLAG_SAT_ACTIVE;
				c->sat_start_ms = now16;
				c->sat_min_ma = cur_ma;
				c->sat_max_ma = cur_ma;
			} else {
				if (cur_ma < c->sat_min_ma) c->sat_min_ma = cur_ma;
				if (cur_ma > c->sat_max_ma) c->sat_max_ma = cur_ma;
				if ((uint16_t)(now16 - c->sat_start_ms) >= CHG_LIMITED_HOLD_MS) {
					uint16_t base = (c->sat_min_ma > CHG_CUTOFF_CURRENT_MA)
						? (uint16_t)((c->sat_min_ma / 50u) * 50u)
						: CHG_CUTOFF_CURRENT_MA;
					if ((uint16_t)(c->sat_max_ma - c->sat_min_ma) > 40u && base >= 100u) {
						base = (uint16_t)(base - 50u);
					}
					c->limited_ma = base;
					c->i_ref_ma = base;
					c->flags |= CHG_FLAG_LIMITED;
					c->flags &= (uint8_t)~CHG_FLAG_SAT_ACTIVE;
					c->state = (uint8_t)CHG_STATE_LIMITED;
				}
			}
		} else {
			c->flags &= (uint8_t)~CHG_FLAG_SAT_ACTIVE;
		}
	} else if (saturated_cc && c->limited_ma >= 150u
		&& i_bat_ma < (int16_t)(c->limited_ma - 25u)) {
		/* Already LIMITED: ratchet down 50 mA if still pinned at max and drooping. */
		if ((c->flags & CHG_FLAG_SAT_ACTIVE) == 0u) {
			c->flags |= CHG_FLAG_SAT_ACTIVE;
			c->sat_start_ms = now16;
		} else if ((uint16_t)(now16 - c->sat_start_ms) >= CHG_LIMITED_HOLD_MS) {
			c->limited_ma = (uint16_t)(c->limited_ma - 50u);
			c->i_ref_ma = c->limited_ma;
			c->sat_start_ms = now16;
		}
	} else {
		c->flags &= (uint8_t)~CHG_FLAG_SAT_ACTIVE;
	}

	/* Release a LIMITED cap upward when the converter is tracking it without saturating,
	 * so a transient supply sag does not lock the charge current low for the whole session. */
	if ((c->flags & CHG_FLAG_LIMITED) != 0u) {
		if (!saturated_cc && i_bat_ma >= (int16_t)(c->limited_ma - 25u)) {
			if (c->rec_armed == 0u) {
				c->rec_armed = 1u;
				c->rec_start_ms = now16;
			} else if ((uint16_t)(now16 - c->rec_start_ms) >= CHG_LIMITED_RECOVER_MS) {
				uint16_t next = (uint16_t)(c->limited_ma + 100u);
				if (next >= c->i_set_ma) {
					c->flags &= (uint8_t)~CHG_FLAG_LIMITED;
					c->i_ref_ma = c->i_set_ma;
					if (c->state == (uint8_t)CHG_STATE_LIMITED) {
						c->state = (uint8_t)CHG_STATE_CC;
					}
				} else {
					c->limited_ma = next;
					c->i_ref_ma = next;
				}
				c->rec_armed = 0u;
			}
		} else {
			c->rec_armed = 0u;
		}
	} else {
		c->rec_armed = 0u;
	}
}

#ifdef CHG_TESTING
void charging_test_limiter_init(uint8_t channel, uint16_t current_ma)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return;
	}
	reset_channel_control_state(channel);
	s_chg[channel].i_set_ma = current_ma;
	s_chg[channel].i_ref_ma = current_ma;
	s_chg[channel].state = (uint8_t)CHG_STATE_CC;
}

void charging_test_limiter_step(uint8_t channel, uint16_t now_ms,
	bool saturated_cc, int16_t i_bat_ma)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return;
	}
	update_limiter_saturation(&s_chg[channel], now_ms, saturated_cc, i_bat_ma);
}
#endif

/* 20 ms dual-loop min-selector PI control step */
uint8_t charging_control_step(uint8_t channel, uint16_t v_bat_mv, int16_t i_bat_ma)
{
	if (channel >= (uint8_t)ACTIVE_CHANNELS) {
		return 0u;
	}

	ChgCtrl_t *c = &s_chg[channel];
	if (c->state == (uint8_t)CHG_STATE_IDLE
		|| c->state == (uint8_t)CHG_STATE_DONE
		|| c->state == (uint8_t)CHG_STATE_FAULT) {
		Channel_SetMode(channel, CH_MODE_OFF);
		c->u_out_q4 = 0u;
		return 0u;
	}

	/* Enforce >= 5 ms deadtime via Channel_SetMode */
	if (!Channel_SetMode(channel, CH_MODE_CHARGE)) {
		pwm_write_q4(channel, 0u, false);
		return 0u;
	}

	batt_chemistry_t chem;
	Channel_GetChemistry(channel, &chem);

	uint16_t v_target = (c->v_target_mv != 0u) ? c->v_target_mv : chem.v_full_mv;
	uint32_t now = sys_millis();
	uint16_t now16 = (uint16_t)now;

	if ((c->flags & CHG_FLAG_TERM_ARMED) == 0u
		&& (uint32_t)(now - c->start_ms) >= CHG_TERM_MIN_RUN_MS) {
		c->flags |= CHG_FLAG_TERM_ARMED;
	}

	/* Trickle timeout & exit management */
	if (c->state == (uint8_t)CHG_STATE_TRICKLE) {
		if (c->trickle_start_ms != 0u
			&& (uint32_t)(now - c->trickle_start_ms) >= 1800000UL) {
			latch_fault_off(channel, FAULT_TIMEOUT);
			return 0u;
		}
		if (v_bat_mv >= chem.v_trickle_exit_mv) {
			c->state = (uint8_t)CHG_STATE_CC;
			c->trickle_start_ms = 0u;
		}
	}

	/* Handle active zero-current OCV / R_path probe window */
	if (c->probe_ticks_left > 0u) {
		c->probe_ticks_left--;
		if (c->probe_ticks_left > 0u) {
			c->u_out_q4 = 0u;
			pwm_write_q4(channel, 0u, false);
			return 0u;
		}
		c->v_ocv_mv = v_bat_mv;
		c->last_probe_ms = now16;
		if (c->probe_i_loaded_ma >= CHG_OCV_PROBE_MIN_I_MA) {
			if (c->probe_v_loaded_mv > v_bat_mv) {
				uint32_t r_meas = ((uint32_t)(c->probe_v_loaded_mv - v_bat_mv) * 1000UL)
					/ (uint32_t)c->probe_i_loaded_ma;
				if (r_meas > CHG_R_PATH_MAX_MOHM) {
					r_meas = CHG_R_PATH_MAX_MOHM;
				}
				c->r_path_mohm = (c->r_path_mohm == 0u)
					? (uint16_t)r_meas
					: (uint16_t)(((uint32_t)c->r_path_mohm + r_meas) >> 1);
			} else {
				c->r_path_mohm >>= 1;
			}
		}
		if (v_bat_mv > (uint16_t)(v_target + CHG_OVP_CUT_MV)) {
			c->u_out_q4 = 0u;
			c->i_cv_q12 = 0L;
			c->i_cc_q12 = 0L;
			c->r_path_mohm = 0u;
			c->v_target_eff_mv = v_target;
			pwm_write_q4(channel, 0u, false);
			return 0u;
		}
		c->u_out_q4 = c->probe_u_saved_q4;
		pwm_write_q4(channel, c->u_out_q4, false);
		return (uint8_t)(c->u_out_q4 >> 4);
	}

	if (g_channels[channel].owner == MODE_OWNER_CHARGE
		|| g_channels[channel].owner == MODE_OWNER_STORAGE
		|| g_channels[channel].owner == MODE_OWNER_CAPACITY) {
		/* UI-only sample; defer to the R-path probe above if it is active. */
		if (c->ui_probe_active) {
			c->u_out_q4 = 0u;
			pwm_write_q4(channel, 0u, false);
			if ((uint32_t)(now - c->ui_probe_start_ms) < UI_OCV_PROBE_HOLD_MS) {
				return 0u;
			}
			c->ui_ocv_mv = v_bat_mv;
			c->ui_ocv_valid = true;
			c->ui_probe_active = false;
			if (v_bat_mv > (uint16_t)(v_target + CHG_OVP_CUT_MV)) {
				return 0u;
			}
			c->u_out_q4 = c->ui_probe_u_saved_q4;
			pwm_write_q4(channel, c->u_out_q4, false);
			return (uint8_t)(c->u_out_q4 >> 4);
		}
		if ((uint32_t)(now - c->last_ui_probe_ms) >= UI_OCV_PROBE_INTERVAL_MS) {
			c->ui_probe_u_saved_q4 = c->u_out_q4;
			c->ui_probe_start_ms = now;
			c->last_ui_probe_ms = now;
			c->ui_probe_active = true;
			c->u_out_q4 = 0u;
			pwm_write_q4(channel, 0u, false);
			return 0u;
		}
	} else {
		c->ui_probe_active = false;
		c->last_ui_probe_ms = now;
	}

	uint16_t i_target_ma = c->i_set_ma;
	if (c->state == (uint8_t)CHG_STATE_TRICKLE) {
		if (i_target_ma > chem.i_trickle_ma) {
			i_target_ma = chem.i_trickle_ma;
		}
		if (i_target_ma > 100u) {
			i_target_ma = 100u;
		}
	} else if ((c->flags & CHG_FLAG_LIMITED) != 0u) {
		i_target_ma = c->limited_ma;
	}

	/* Low-pass the current used for IR compensation (1/4 per 20 ms tick) so measurement
	 * noise does not modulate the CV setpoint. Probe ticks return earlier and never reach here. */
	if (c->i_filt_ma <= 0) {
		c->i_filt_ma = i_bat_ma;
	} else {
		c->i_filt_ma = (int16_t)(c->i_filt_ma + div_pow2_sym((int16_t)(i_bat_ma - c->i_filt_ma), 2u));
	}
	uint16_t v_target_eff = compute_ir_comp_target_mv(c, v_target, c->i_filt_ma);
	c->v_target_eff_mv = v_target_eff;

	/* Immediate hardware safety checks */
	if (v_bat_mv > (uint16_t)(v_target_eff + CHG_OVP_CUT_MV)) {
		c->u_out_q4 = 0u;
		c->i_cv_q12 = 0L;
		c->i_cc_q12 = 0L;
		pwm_write_q4(channel, 0u, false);
		return 0u;
	}

	uint16_t i_ocp_base = (c->i_ref_ma > 0u) ? c->i_ref_ma : i_target_ma;
	uint32_t i_ocp_limit = ((uint32_t)i_ocp_base * CHG_OCP_LIMIT_PCT) / 100UL
		+ CHG_OCP_OFFSET_MA;
	if (i_ocp_limit > CHG_HARD_OCP_MAX_MA) {
		i_ocp_limit = CHG_HARD_OCP_MAX_MA;
	}
	int16_t i_ocp_thresh = (i_ocp_limit > 32767UL) ? 32767 : (int16_t)i_ocp_limit;
	if (i_bat_ma > i_ocp_thresh) {
		if ((c->flags & CHG_FLAG_OCP_ACTIVE) == 0u) {
			c->flags |= CHG_FLAG_OCP_ACTIVE;
			c->ocp_start_ms = now16;
		} else if ((uint16_t)(now16 - c->ocp_start_ms) >= CHG_OCP_HOLD_MS) {
			latch_fault_off(channel, FAULT_OCP);
			return 0u;
		}
	} else {
		c->flags &= (uint8_t)~CHG_FLAG_OCP_ACTIVE;
	}

	/* Soft-start from OCR=0 up to conservative feed-forward duty below OCV (791/1024 ~= 4096/5300) */
	if ((c->flags & CHG_FLAG_SEEDED) == 0u) {
		uint16_t u_ff = (uint16_t)(((uint32_t)v_bat_mv * 791UL) >> 10);
		if (u_ff > CHG_DUTY_Q12_MAX) {
			u_ff = CHG_DUTY_Q12_MAX;
		}
		if (i_bat_ma >= 10 || c->u_out_q4 >= u_ff) {
			int32_t seed_q12 = (int32_t)c->u_out_q4 << 8;
			c->i_cc_q12 = seed_q12;
			c->i_cv_q12 = seed_q12;
			c->flags |= CHG_FLAG_SEEDED;
		} else {
			uint16_t next_u = (uint16_t)(c->u_out_q4 + CHG_SOFTSTART_STEP_Q4);
			if (next_u > u_ff) {
				next_u = u_ff;
			}
			c->u_out_q4 = next_u;
			pwm_write_q4(channel, next_u, false);
			return (uint8_t)(next_u >> 4);
		}
	}

	/* Trigger periodic or early unloaded OCV probe so path IR drop does not force early CV */
	if (c->state != (uint8_t)CHG_STATE_TRICKLE
		&& i_bat_ma >= CHG_OCV_PROBE_MIN_I_MA) {
		uint16_t dt_probe = (uint16_t)(now16 - c->last_probe_ms);
		uint16_t probe_thresh = (c->r_path_mohm == 0u)
			? ((v_target > 100u) ? (uint16_t)(v_target - 100u) : 0u)
			: ((v_target_eff > 50u) ? (uint16_t)(v_target_eff - 50u) : 0u);
		uint16_t early_cd = (c->r_path_mohm == 0u) ? CHG_OCV_PROBE_EARLY_MS : 1000u;
		bool probe_due = dt_probe >= CHG_OCV_PROBE_INTERVAL_MS;
		/* R_path still unknown: measure it early in CC (well before the voltage knee) */
		bool probe_seed = (c->r_path_mohm == 0u)
			&& (uint32_t)(now - c->start_ms) >= CHG_R_SEED_DELAY_MS
			&& dt_probe >= 1000u;
		bool probe_early = (v_bat_mv >= probe_thresh)
			&& (c->v_ocv_mv == 0u || c->v_ocv_mv < (uint16_t)(v_target - 50u))
			&& (dt_probe >= early_cd);
		if (probe_due || probe_early || probe_seed) {
			c->probe_v_loaded_mv = v_bat_mv;
			c->probe_i_loaded_ma = i_bat_ma;
			c->probe_u_saved_q4 = c->u_out_q4;
			c->probe_ticks_left = CHG_OCV_PROBE_TICKS;
			c->u_out_q4 = 0u;
			pwm_write_q4(channel, 0u, false);
			return 0u;
		}
	}

	/* Setpoint slew <= 500 mA/s */
	if ((c->flags & CHG_FLAG_LIMITED) == 0u) {
		c->i_ref_ma = step_slew_u16(c->i_ref_ma, i_target_ma, CHG_I_SLEW_MA_PER_TICK);
	}

	/* Dual-loop PI controllers in Q8.12 / Q8.4 */
	int16_t e_cc = clamp_i16((int16_t)c->i_ref_ma - i_bat_ma, -1500, 1500);
	int16_t e_cv = clamp_i16((int16_t)v_target_eff - (int16_t)v_bat_mv, -1000, 1000);

	/* Kp_cc = 8/256 = 1/32 (>>5), Kp_cv = 16/256 = 1/16 (>>4) */
	int16_t p_cc_q4 = div_pow2_sym(e_cc, 5u);
	int16_t p_cv_q4 = div_pow2_sym(e_cv, 4u);

	/* Ki_cc_tick = 20/256, Ki_cv_tick = 48/256 */
	int32_t d_i_cc_q12 = chg_tick_dt_ok ? ((int32_t)e_cc * CHG_CC_KI_TICK_Q8) : 0L;
	int32_t d_i_cv_q12 = chg_tick_dt_ok ? ((int32_t)e_cv * CHG_CV_KI_TICK_Q8) : 0L;

	int32_t i_cc_next = step_int_q12(c->i_cc_q12, d_i_cc_q12);
	int32_t i_cv_next = step_int_q12(c->i_cv_q12, d_i_cv_q12);

	int16_t u_cc = clamp_i16((int16_t)(i_cc_next >> 8) + p_cc_q4, 0, (int16_t)CHG_DUTY_Q12_MAX);
	int16_t u_cv = clamp_i16((int16_t)(i_cv_next >> 8) + p_cv_q4, 0, (int16_t)CHG_DUTY_Q12_MAX);

	bool cc_wins = (u_cc <= u_cv);
	int16_t u_sel = cc_wins ? u_cc : u_cv;
	uint8_t sat_flag = 0u;
	if (u_sel >= (int16_t)CHG_DUTY_Q12_MAX) {
		u_sel = (int16_t)CHG_DUTY_Q12_MAX;
		sat_flag = 1u;
	} else if (u_sel <= 0) {
		u_sel = 0;
		sat_flag = 2u;
	}

	/* Anti-windup & bumpless back-calculation */
	if (cc_wins) {
		if (!((sat_flag == 1u && d_i_cc_q12 > 0L) || (sat_flag == 2u && d_i_cc_q12 < 0L))) {
			c->i_cc_q12 = i_cc_next;
		}
		int32_t track = ((int32_t)u_sel - (int32_t)p_cv_q4) << 8;
		c->i_cv_q12 = step_int_q12(track, 0L);
	} else {
		if (!((sat_flag == 1u && d_i_cv_q12 > 0L) || (sat_flag == 2u && d_i_cv_q12 < 0L))) {
			c->i_cv_q12 = i_cv_next;
		}
		int32_t track = ((int32_t)u_sel - (int32_t)p_cc_q4) << 8;
		c->i_cc_q12 = step_int_q12(track, 0L);
	}

	/* Saturation / weak-supply LIMITED detection + ratchet-down */
	update_limiter_saturation(c, now16, sat_flag == 1u && cc_wins, i_bat_ma);

	/* GUI label derivation with >= 300 ms dwell (never gates control) */
	if (c->state == (uint8_t)CHG_STATE_CC || c->state == (uint8_t)CHG_STATE_CV) {
		bool want_cv = !cc_wins;
		bool cur_is_cv = (c->state == (uint8_t)CHG_STATE_CV);
		if (want_cv != cur_is_cv) {
			if ((c->flags & CHG_FLAG_DWELL_PENDING) == 0u
				|| (((c->flags & CHG_FLAG_DWELL_TARGET_CV) != 0u) != want_cv)) {
				c->flags |= CHG_FLAG_DWELL_PENDING;
				if (want_cv) {
					c->flags |= CHG_FLAG_DWELL_TARGET_CV;
				} else {
					c->flags &= (uint8_t)~CHG_FLAG_DWELL_TARGET_CV;
				}
				c->dwell_start_ms = now16;
			} else if ((uint16_t)(now16 - c->dwell_start_ms) >= CHG_MODE_DWELL_MS) {
				c->state = want_cv ? (uint8_t)CHG_STATE_CV : (uint8_t)CHG_STATE_CC;
				c->flags &= (uint8_t)~CHG_FLAG_DWELL_PENDING;
			}
		} else {
			c->flags &= (uint8_t)~CHG_FLAG_DWELL_PENDING;
		}
	}

	/* CV-phase time limit: a slow taper must not run until the 6 h cycle timeout. */
	if (!cc_wins && c->state != (uint8_t)CHG_STATE_TRICKLE
		&& (c->flags & CHG_FLAG_TERM_ARMED) != 0u) {
		if (c->cv_timing == 0u) {
			c->cv_timing = 1u;
			c->cv_start_ms = now;
		} else if ((uint32_t)(now - c->cv_start_ms) >= CHG_CV_MAX_MS) {
			latch_fault_off(channel, FAULT_TIMEOUT);
			return 0u;
		}
	} else if (c->state == (uint8_t)CHG_STATE_CC) {
		c->cv_timing = 0u;
	}

	/* Termination: CV selected AND I_meas <= max(50 mA, 5% of I_set) for 3 s, after 5 s min run */
	uint16_t i_cutoff = c->i_set_ma / 20u;
	if (i_cutoff < CHG_CUTOFF_CURRENT_MA) {
		i_cutoff = CHG_CUTOFF_CURRENT_MA;
	}
	uint16_t termination_voltage_mv = (v_target > CHG_TERM_VOLTAGE_MARGIN_MV)
		? (uint16_t)(v_target - CHG_TERM_VOLTAGE_MARGIN_MV) : 0u;
	if (!cc_wins
		&& (c->flags & CHG_FLAG_TERM_ARMED) != 0u
		&& v_bat_mv >= termination_voltage_mv
		&& i_bat_ma >= 0
		&& i_bat_ma <= (int16_t)i_cutoff) {
		if ((c->flags & CHG_FLAG_CV_TAPER) == 0u) {
			c->flags |= CHG_FLAG_CV_TAPER;
			c->taper_start_ms = now16;
		} else if ((uint16_t)(now16 - c->taper_start_ms) >= CHG_CV_TERMINATION_MS) {
			c->state = (uint8_t)CHG_STATE_DONE;
			c->u_out_q4 = 0u;
			Channel_SetMode(channel, CH_MODE_OFF);
			return 0u;
		}
	} else {
		c->flags &= (uint8_t)~CHG_FLAG_CV_TAPER;
	}

	uint16_t final_q4 = (uint16_t)u_sel;
	c->u_out_q4 = final_q4;
	pwm_write_q4(channel, final_q4, false);
	return (uint8_t)(final_q4 >> 4);
}
