#include <stdbool.h>
#include <stdint.h>
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/wdt.h>
#include <util/atomic.h>

#include "Buzzer.h"
#include "Battery.h"
#include "Charging.h"
#include "Capacity.h"
#include "Discharging.h"
#include "Encoder.h"
#include "OLED_Screen.h"
#include "Storage.h"
#include "config.h"
#include "ina233.h"
#include "twi.h"

/* ---- System timebase (Timer0, exact 19.2 kHz -> 1.000 ms + DDS buzzer) ---- */
volatile uint32_t g_sys_millis = 0u;
static volatile uint32_t g_timer0_ticks = 0u;

ISR(TIMER0_COMPA_vect)
{
	static uint16_t s_ms_acc = 0u;

	g_timer0_ticks++;

	/* Exact 1.000 ms timebase from 19,200 Hz */
	s_ms_acc += TIMER0_TICK_INC;
	if (s_ms_acc >= TIMER0_FREQ_HZ) {
		s_ms_acc -= TIMER0_FREQ_HZ;
		g_sys_millis++;
		buzzer_tick_1ms_isr();
	}
}

/* P03 P05 P06 */

uint32_t sys_millis(void)
{
	uint32_t ms;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		ms = g_sys_millis;
	}
	return ms;
}

static uint16_t timer0_ticks_now_16(void)
{
	uint16_t ticks;

	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		ticks = (uint16_t)g_timer0_ticks;
	}
	return ticks;
}

/* ---- SoC Lookup Tables & Hardware/Chemistry Descriptor Table (PROGMEM) ---- */
const uint16_t CH1_SOC_VOLTAGE_MV[CH1_SOC_LUT_COUNT] PROGMEM = CH1_SOC_VOLTAGE_LUT;
const uint8_t CH1_SOC_PERCENT[CH1_SOC_LUT_COUNT] PROGMEM = CH1_SOC_PERCENT_LUT;

const uint16_t CH2_SOC_VOLTAGE_MV[CH2_SOC_LUT_COUNT] PROGMEM = CH2_SOC_VOLTAGE_LUT;
const uint8_t CH2_SOC_PERCENT[CH2_SOC_LUT_COUNT] PROGMEM = CH2_SOC_PERCENT_LUT;

static const char s_ch1_name[] PROGMEM = "LI-ION";
static const char s_ch2_name[] PROGMEM = "LIFEPO4";
static const char s_ch3_name[] PROGMEM = "CH3";
static const char s_ch4_name[] PROGMEM = "CH4";

static const ChannelDesc_t s_channel_desc[TOTAL_CHANNELS] PROGMEM = {
	{
		&PORTB, _BV(CHARGE1_BIT), &TCCR1A, _BV(COM1A1) | _BV(COM1A0), &OCR1AL,
		&PORTB, _BV(DISCHARGE1_BIT), INA233_CH1_I2C_ADDRESS, s_ch1_name,
		{
			CH1_FULL_CHARGE_MV, CH1_STORAGE_MV, CH1_SAFE_CUTOFF_MV, CH1_DSG_MENU_MAX_MV,
			CH1_TRICKLE_ENTER_MV, CH1_TRICKLE_EXIT_MV, CH1_TRICKLE_CURRENT_MA,
			CH1_SOC_LUT_COUNT, CH1_SOC_VOLTAGE_MV, CH1_SOC_PERCENT
		}
	},
	{
		&PORTB, _BV(CHARGE2_BIT), &TCCR1A, _BV(COM1B1) | _BV(COM1B0), &OCR1BL,
		&PORTB, _BV(DISCHARGE2_BIT), INA233_CH2_I2C_ADDRESS, s_ch2_name,
		{
			CH2_FULL_CHARGE_MV, CH2_STORAGE_MV, CH2_SAFE_CUTOFF_MV, CH2_DSG_MENU_MAX_MV,
			CH2_TRICKLE_ENTER_MV, CH2_TRICKLE_EXIT_MV, CH2_TRICKLE_CURRENT_MA,
			CH2_SOC_LUT_COUNT, CH2_SOC_VOLTAGE_MV, CH2_SOC_PERCENT
		}
	},
	{
		&PORTB, _BV(CHARGE3_BIT), &TCCR2A, _BV(COM2A1) | _BV(COM2A0), &OCR2A,
		&PORTB, _BV(DISCHARGE3_BIT), INA233_CH3_I2C_ADDRESS, s_ch3_name,
		{
			CH3_FULL_CHARGE_MV, CH3_STORAGE_MV, CH3_SAFE_CUTOFF_MV, CH3_DSG_MENU_MAX_MV,
			CH3_TRICKLE_ENTER_MV, CH3_TRICKLE_EXIT_MV, CH3_TRICKLE_CURRENT_MA,
			CH3_SOC_LUT_COUNT, CH3_SOC_VOLTAGE_MV, CH3_SOC_PERCENT
		}
	},
	{
		&PORTD, _BV(CHARGE4_BIT), &TCCR2A, _BV(COM2B1) | _BV(COM2B0), &OCR2B,
		&PORTC, _BV(DISCHARGE4_BIT), INA233_CH4_I2C_ADDRESS, s_ch4_name,
		{
			CH4_FULL_CHARGE_MV, CH4_STORAGE_MV, CH4_SAFE_CUTOFF_MV, CH4_DSG_MENU_MAX_MV,
			CH4_TRICKLE_ENTER_MV, CH4_TRICKLE_EXIT_MV, CH4_TRICKLE_CURRENT_MA,
			CH4_SOC_LUT_COUNT, CH4_SOC_VOLTAGE_MV, CH4_SOC_PERCENT
		}
	}
};

void Channel_GetDesc(uint8_t channel, ChannelDesc_t *out)
{
	uint8_t idx = (channel < TOTAL_CHANNELS) ? channel : 0u;
	memcpy_P(out, &s_channel_desc[idx], sizeof(ChannelDesc_t));
}

void Channel_GetChemistry(uint8_t channel, batt_chemistry_t *out)
{
	uint8_t idx = (channel < TOTAL_CHANNELS) ? channel : 0u;
	memcpy_P(out, &s_channel_desc[idx].chem, sizeof(batt_chemistry_t));
}

/* ---- Global objects ---- */
static bool s_oled_ready = false;
static ina233_raw_sample_t s_oled_samples[INA233_CHANNEL_COUNT];
static int16_t s_oled_current_ma[INA233_CHANNEL_COUNT];
static int16_t s_last_valid_ma[INA233_CHANNEL_COUNT];
static uint16_t s_last_valid_v_mv[INA233_CHANNEL_COUNT];
static bool s_oled_probe_sample[INA233_CHANNEL_COUNT];

/* Unified per-channel owner & state (R10 / Phase 3) */
ChannelState_t g_channels[ACTIVE_CHANNELS];
static uint8_t s_ovp_count[ACTIVE_CHANNELS];
static uint8_t s_ocp_count[ACTIVE_CHANNELS];
static uint8_t s_open_count[ACTIVE_CHANNELS];
static uint8_t s_presence_known_mask;
static uint8_t s_presence_mask;
static int16_t i_avg_500ms_ma[ACTIVE_CHANNELS];
static int32_t s_i_sum_500ms_ma[ACTIVE_CHANNELS];
static uint8_t s_i_count_500ms[ACTIVE_CHANNELS];

static void channel_stop_all(uint8_t channel)
{
	Channel_SetMode(channel, CH_MODE_OFF);
	charging_stop(channel);
	discharging_stop(channel);
	storage_stop(channel);
	capacity_stop(channel);
}

static void channel_latch_fault(uint8_t channel, uint8_t fault_code)
{
	if (g_channels[channel].top_state == STATE_RUNNING) {
		g_channels[channel].cycle_elapsed_ms =
			sys_millis() - g_channels[channel].cycle_start_ms;
	}
	channel_stop_all(channel);
	g_channels[channel].owner = MODE_OWNER_NONE;
	g_channels[channel].fault_code = fault_code;
	g_channels[channel].top_state = STATE_FAULT;
}

static bool channel_in_ui_charging_phase(uint8_t channel)
{
	mode_owner_t owner = g_channels[channel].owner;
	return owner == MODE_OWNER_CHARGE
		|| (owner == MODE_OWNER_STORAGE
			&& storage_get_state(channel) == STG_STATE_SUB_CHARGE)
		|| (owner == MODE_OWNER_CAPACITY
			&& capacity_get_state(channel) == CAP_STATE_STAGE2_CHARGE);
}

static bool channel_in_ui_discharging_phase(uint8_t channel)
{
	mode_owner_t owner = g_channels[channel].owner;
	return owner == MODE_OWNER_DISCHARGE
		|| (owner == MODE_OWNER_STORAGE
			&& storage_get_state(channel) == STG_STATE_SUB_DISCHARGE)
		|| (owner == MODE_OWNER_CAPACITY
			&& capacity_get_state(channel) == CAP_STATE_STAGE1_DISCHARGE);
}

static void update_current_average(uint8_t channel, int16_t current_ma)
{
	if (s_oled_probe_sample[channel]
		|| charging_ui_probe_active(channel)
		|| discharging_ui_probe_active(channel)) {
		s_oled_probe_sample[channel] = false;
		return;
	}

	if (!charging_is_active(channel) && !discharging_is_active(channel)) {
		i_avg_500ms_ma[channel] = current_ma;
		s_i_sum_500ms_ma[channel] = 0L;
		s_i_count_500ms[channel] = 0u;
		return;
	}

	if (s_i_count_500ms[channel] == 0u) {
		i_avg_500ms_ma[channel] = current_ma;
		s_i_sum_500ms_ma[channel] = current_ma;
		s_i_count_500ms[channel] = 1u;
		return;
	}

	s_i_sum_500ms_ma[channel] += current_ma;
	s_i_count_500ms[channel]++;
	if (s_i_count_500ms[channel] >= 10u) {
		i_avg_500ms_ma[channel] =
			(int16_t)(s_i_sum_500ms_ma[channel] / 10L);
		s_i_sum_500ms_ma[channel] = 0L;
		s_i_count_500ms[channel] = 0u;
	}
}

static void channel_complete_mode(uint8_t ch)
{
	if (ch >= ACTIVE_CHANNELS) {
		return;
	}
	Channel_SetMode(ch, CH_MODE_OFF);
	if (g_channels[ch].top_state == STATE_RUNNING) {
		mode_owner_t finished_owner = g_channels[ch].owner;
		g_channels[ch].cycle_elapsed_ms = sys_millis() - g_channels[ch].cycle_start_ms;
		g_channels[ch].top_state = STATE_DONE;
		g_channels[ch].owner = MODE_OWNER_NONE;
		/* Only a full charge / capacity test ends at 100 %; discharge and storage do not. */
		if (finished_owner == MODE_OWNER_CHARGE || finished_owner == MODE_OWNER_CAPACITY) {
			soc_display[ch] = 100u;
		}
		Buzzer_PlayComplete();
	}
}

void Channel_ResetCycleTimer(uint8_t channel)
{
	if (channel < ACTIVE_CHANNELS) {
		g_channels[channel].cycle_start_ms = sys_millis();
		g_channels[channel].cycle_elapsed_ms = 0u;
	}
}

uint32_t Channel_GetCycleElapsedMs(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return 0u;
	}
	if (g_channels[channel].top_state == STATE_RUNNING) {
		return sys_millis() - g_channels[channel].cycle_start_ms;
	}
	return g_channels[channel].cycle_elapsed_ms;
}

void Channel_StopMode(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return;
	}
	charging_stop(channel);
	discharging_stop(channel);
	storage_stop(channel);
	capacity_stop(channel);
	Channel_SetMode(channel, CH_MODE_OFF);
	g_channels[channel].owner = MODE_OWNER_NONE;
	g_channels[channel].cycle_elapsed_ms = 0u;
	Buzzer_CancelMelody(); /* P05: manual stop is silent */
	if (g_channels[channel].top_state != STATE_FAULT) {
		g_channels[channel].top_state = STATE_IDLE;
	}
}

void Channel_StartMode(uint8_t channel, mode_owner_t owner, uint16_t current_ma, uint16_t cutoff_mv)
{
	if (channel >= ACTIVE_CHANNELS || g_channels[channel].top_state == STATE_FAULT) {
		return;
	}
	Channel_StopMode(channel);
	Buzzer_CancelMelody();
	if (!g_channels[channel].sample_valid) {
		return;
	}

	uint32_t now = sys_millis();
	g_channels[channel].owner = owner;
	g_channels[channel].top_state = STATE_RUNNING;
	g_channels[channel].fault_code = FAULT_NONE;
	if (owner == MODE_OWNER_CHARGE
		|| owner == MODE_OWNER_STORAGE
		|| owner == MODE_OWNER_CAPACITY) {
		g_channels[channel].selected_current_ma = current_ma;
	}
	s_ovp_count[channel] = 0u;
	s_ocp_count[channel] = 0u;
	s_open_count[channel] = 0u;
	s_i_sum_500ms_ma[channel] = 0L;
	s_i_count_500ms[channel] = 0u;
	i_avg_500ms_ma[channel] = g_channels[channel].i_bat_ma;
	g_channels[channel].cycle_start_ms = now;
	g_channels[channel].cycle_elapsed_ms = 0u;
	g_channels[channel].last_dsg_step_ms = now;

	switch (owner) {
	case MODE_OWNER_CHARGE: {
		batt_chemistry_t chem;
		Channel_GetChemistry(channel, &chem);
		charging_start(channel, current_ma, chem.v_full_mv);
		break;
	}
	case MODE_OWNER_DISCHARGE:
		discharging_start(channel, cutoff_mv);
		break;
	case MODE_OWNER_STORAGE:
		storage_start(channel, current_ma);
		break;
	case MODE_OWNER_CAPACITY:
		capacity_menu_enable(channel);
		capacity_start(channel, current_ma);
		break;
	default:
		Channel_StopMode(channel);
		break;
	}
}

static void refresh_samples(ina233_device_t devices[INA233_CHANNEL_COUNT],
	ina233_raw_sample_t samples[INA233_CHANNEL_COUNT],
	const bool device_ready[INA233_CHANNEL_COUNT],
	bool sample_valid[INA233_CHANNEL_COUNT],
	uint16_t sample_ticks[INA233_CHANNEL_COUNT])
{
	uint8_t channel;

	for (channel = 0u; channel < (uint8_t)INA233_CHANNEL_COUNT; ++channel) {
		bool ok = device_ready[channel]
			&& ina233_read_sample(&devices[channel], &samples[channel]);
		sample_valid[channel] = ok;
		g_channels[channel].sample_valid = ok;
		if (ok) {
			sample_ticks[channel] = timer0_ticks_now_16();
			g_channels[channel].i2c_fail_count = 0u;
			g_channels[channel].v_bat_mv = samples[channel].bus_voltage_mv;
			g_channels[channel].i_bat_ma = samples[channel].current_ma;
			bool ui_charging_phase = channel_in_ui_charging_phase(channel);
			bool ui_discharging_phase = channel_in_ui_discharging_phase(channel);
			bool in_probe = charging_ui_probe_active(channel)
				|| discharging_ui_probe_active(channel);
			uint16_t ui_ocv_mv;

			s_oled_samples[channel] = samples[channel];
			s_oled_probe_sample[channel] =
				s_oled_probe_sample[channel] || in_probe;
			if (in_probe) {
				s_oled_samples[channel].current_ma = s_last_valid_ma[channel];
			} else {
				s_last_valid_ma[channel] = samples[channel].current_ma;
			}
			s_oled_current_ma[channel] = i_avg_500ms_ma[channel];

			if (ui_discharging_phase) {
				if (discharging_get_ui_ocv_mv(channel, &ui_ocv_mv)) {
					s_oled_samples[channel].bus_voltage_mv = ui_ocv_mv;
					s_last_valid_v_mv[channel] = ui_ocv_mv;
				} else if (in_probe) {
					s_oled_samples[channel].bus_voltage_mv =
						s_last_valid_v_mv[channel];
				} else {
					s_last_valid_v_mv[channel] = samples[channel].bus_voltage_mv;
				}
			} else if (ui_charging_phase) {
				if (in_probe) {
					s_oled_samples[channel].bus_voltage_mv =
						s_last_valid_v_mv[channel];
				} else {
					s_last_valid_v_mv[channel] = samples[channel].bus_voltage_mv;
				}
			} else {
				s_last_valid_v_mv[channel] = samples[channel].bus_voltage_mv;
			}

			uint8_t channel_mask = (uint8_t)(1u << channel);
			bool present = samples[channel].bus_voltage_mv >= BATT_PRESENCE_THRESHOLD_MV;
			if ((s_presence_known_mask & channel_mask) != 0u
				&& (s_presence_mask & channel_mask) == 0u
				&& present) {
				Buzzer_PlayBatteryInserted();
			}
			s_presence_known_mask |= channel_mask;
			if (present) {
				s_presence_mask |= channel_mask;
			} else {
				s_presence_mask &= (uint8_t)~channel_mask;
			}

			batt_chemistry_t chem;
			Channel_GetChemistry(channel, &chem);
			bool charging_owner = g_channels[channel].owner == MODE_OWNER_CHARGE
				|| (g_channels[channel].owner == MODE_OWNER_STORAGE
					&& storage_get_state(channel) == STG_STATE_SUB_CHARGE)
				|| (g_channels[channel].owner == MODE_OWNER_CAPACITY
					&& capacity_get_state(channel) == CAP_STATE_STAGE2_CHARGE);
			uint16_t v_ovp_base = charging_is_active(channel)
				? charging_get_effective_target_mv(channel)
				: chem.v_full_mv;
			if (v_ovp_base < chem.v_full_mv) {
				v_ovp_base = chem.v_full_mv;
			}
			/* Compensated-target OVP, plus an independent fixed limit that does not trust the
			 * IR-compensated target: at low current the resistive drop is negligible, so the
			 * terminal must be within 100 mV of the chemistry's full voltage. */
			bool ovp_comp = charging_owner
				&& samples[channel].current_ma >= 10
				&& samples[channel].bus_voltage_mv > (uint16_t)(v_ovp_base + 150u);
			bool ovp_hard = charging_owner
				&& samples[channel].current_ma >= 10
				&& samples[channel].current_ma <= 50
				&& samples[channel].bus_voltage_mv > (uint16_t)(chem.v_full_mv + 100u);
			if (ovp_comp || ovp_hard) {
				if (s_ovp_count[channel] < 3u) {
					s_ovp_count[channel]++;
				}
			} else {
				s_ovp_count[channel] = 0u;
			}

			uint16_t ocp_base_ma = g_channels[channel].selected_current_ma;
			bool current_limited_mode = g_channels[channel].owner == MODE_OWNER_CHARGE
				|| g_channels[channel].owner == MODE_OWNER_STORAGE
				|| g_channels[channel].owner == MODE_OWNER_CAPACITY;
			if (ocp_base_ma == 0u || !current_limited_mode) {
				ocp_base_ma = CHG_CURRENT_MAX_MA;
			}
			uint32_t ocp_limit = ((uint32_t)ocp_base_ma * CHG_OCP_LIMIT_PCT) / 100UL
				+ CHG_OCP_OFFSET_MA;
			if (ocp_limit > CHG_HARD_OCP_MAX_MA) {
				ocp_limit = CHG_HARD_OCP_MAX_MA;
			}
			if (g_channels[channel].owner != MODE_OWNER_NONE
				&& ((int32_t)samples[channel].current_ma > (int32_t)ocp_limit
					|| -(int32_t)samples[channel].current_ma > (int32_t)ocp_limit)) {
				if (s_ocp_count[channel] < 3u) {
					s_ocp_count[channel]++;
				}
			} else {
				s_ocp_count[channel] = 0u;
			}

			if (s_ovp_count[channel] >= 3u) {
				channel_latch_fault(channel, FAULT_OVP);
				continue;
			}
			if (s_ocp_count[channel] >= 3u) {
				channel_latch_fault(channel, FAULT_OCP);
				continue;
			}

			uint32_t elapsed = Channel_GetCycleElapsedMs(channel);
			charging_state_t cs = charging_get_state(channel);
			bool low_current_open = g_channels[channel].owner == MODE_OWNER_CHARGE
				&& (cs == CHG_STATE_CC || cs == CHG_STATE_LIMITED)
				&& charging_get_pwm(channel) > 40u
				&& samples[channel].current_ma < 10;
			bool ovp_float_open = charging_owner
				&& samples[channel].bus_voltage_mv > (uint16_t)(v_ovp_base + CHG_OVP_CUT_MV)
				&& samples[channel].current_ma < 10;
			bool low_voltage_open =
				samples[channel].bus_voltage_mv < BATT_PRESENCE_THRESHOLD_MV;
			if (g_channels[channel].owner != MODE_OWNER_NONE
				&& elapsed >= 1000UL
				&& (low_current_open || ovp_float_open || low_voltage_open)) {
				if (s_open_count[channel] < 11u) {
					s_open_count[channel]++;
				}
			} else {
				s_open_count[channel] = 0u;
			}
			if (s_open_count[channel] >= 11u) {
				channel_stop_all(channel);
				g_channels[channel].owner = MODE_OWNER_NONE;
				g_channels[channel].fault_code = FAULT_OPEN;
				g_channels[channel].cycle_elapsed_ms = 0u;
				g_channels[channel].top_state = STATE_DISCONNECTED;
			}
		} else {
			s_ovp_count[channel] = 0u;
			s_ocp_count[channel] = 0u;
			s_open_count[channel] = 0u;
			s_i_sum_500ms_ma[channel] = 0L;
			s_i_count_500ms[channel] = 0u;
			if (g_channels[channel].i2c_fail_count < 255u) {
				g_channels[channel].i2c_fail_count++;
			}
			if (g_channels[channel].owner != MODE_OWNER_NONE) {
				charging_notify_twi_error(channel);
				if (g_channels[channel].i2c_fail_count >= I2C_FAULT_LIMIT) {
					channel_latch_fault(channel, FAULT_I2C);
				}
			}
		}
	}
}

int main(void)
{
	MCUSR &= (uint8_t)~_BV(WDRF); /* P10-SAFETY: clear watchdog reset cause */
	wdt_disable();
	wdt_enable(WDTO_500MS); /* P12: retain watchdog with 500 ms timeout */
	/* -----------------------------------------------------------------
	 * PROMPT BLOCK 02: SAFE BOOT INITIALIZATION
	 * Execute as FIRST lines of main() BEFORE configuring DDRx:
	 * Pre-latch all PMOS gates HIGH (OFF) and NMOS gates LOW (OFF)
	 * ----------------------------------------------------------------- */
	DDRD &= (uint8_t)~_BV(INA233_ALERT_BIT);
	PORTD &= (uint8_t)~_BV(INA233_ALERT_BIT);
	PORTB |= (1 << PB1) | (1 << PB2) | (1 << PB3);    /* Pre-latch CHG_MOSFET1..3 HIGH (PMOS OFF) */
	PORTD |= (1 << PD3);                              /* Pre-latch CHG_MOSFET4 HIGH (PMOS OFF) */
	PORTB &= ~((1 << PB0) | (1 << PB4) | (1 << PB5)); /* Pre-latch DSG_MOSFET1..3 LOW (NMOS OFF) */
	PORTC &= ~(1 << PC0);                             /* Pre-latch DSG_MOSFET4 LOW (NMOS OFF) */
	BUZZER_PORT &= (uint8_t)~_BV(BUZZER_BIT);         /* Pre-latch Buzzer LOW */

	/* Safe output configuration with zero reset glitch */
	DDRB |= (1 << PB1) | (1 << PB2) | (1 << PB3) | (1 << PB0) | (1 << PB4) | (1 << PB5);
	DDRD |= (1 << PD3);
	BUZZER_DDR |= _BV(BUZZER_BIT);
	DDRC |= (1 << PC0);

	/* -----------------------------------------------------------------
	 * Configure Timer0 at 19.200 kHz exact (CTC mode)
	 * Prescaler = 8, OCR0A = 95 -> 14,745,600 / (8 * 96) = 19,200 Hz
	 * ----------------------------------------------------------------- */
	TCCR0A = _BV(WGM01);                          /* CTC mode */
	TCCR0B = _BV(CS01);                           /* Prescaler = 8 */
	OCR0A = (uint8_t)TIMER0_OCR0A;                /* 95 -> 19.2 kHz exact */
	OCR0B = 0;
	TCNT0 = 0;
	TIFR0 = _BV(OCF0A) | _BV(OCF0B);
	TIMSK0 = _BV(OCIE0A);                         /* Enable Compare Match A ISR */

	/* Initialize Subsystems */
	charging_init();
	discharging_init();
	storage_init();
	capacity_init();
	encoder_init();
	buzzer_init();

	/* INA233 ALERT line: PD5 input with internal pull-up disabled (external 5.1k R14) */
	INA233_ALERT_DDR &= (uint8_t)~_BV(INA233_ALERT_BIT);
	INA233_ALERT_PORT &= (uint8_t)~_BV(INA233_ALERT_BIT);

	/* Hardware TWI (400 kHz) */
	twi_init();

	/* Initialize unified channel state & INA233 telemetry chips from PROGMEM descriptors */
	ina233_device_t devices[INA233_CHANNEL_COUNT] = {{0}};
	ina233_raw_sample_t samples[INA233_CHANNEL_COUNT] = {{0}};
	bool device_ready[INA233_CHANNEL_COUNT] = {false};
	bool sample_valid[INA233_CHANNEL_COUNT] = {false};
	uint16_t sample_ticks[INA233_CHANNEL_COUNT] = {0u};

	for (uint8_t ch = 0u; ch < (uint8_t)INA233_CHANNEL_COUNT; ++ch) {
		ChannelDesc_t desc;
		Channel_GetDesc(ch, &desc);
		g_channels[ch].selected_current_ma = CHG_CURRENT_DEFAULT_MA;
		g_channels[ch].selected_cutoff_idx = 0u;
		device_ready[ch] = ina233_device_init(&devices[ch], desc.ina233_addr);
		capacity_set_device(ch, &devices[ch]);
	}

	/* Initial telemetry read */
	refresh_samples(devices, samples, device_ready, sample_valid, sample_ticks);

	/* Initialize OLED display */
	s_oled_ready = oled_screen_init();
	if (s_oled_ready) {
		bool alert_active = (INA233_ALERT_PIN & _BV(INA233_ALERT_BIT)) == 0u;
		oled_screen_render(sample_valid, samples, i_avg_500ms_ma,
			alert_active);
		while (oled_screen_task()) {}
	}

	/* P03: queue startup arpeggio immediately before interrupt enable */
	Buzzer_PlayStartup();

	/* Enable global interrupts */
	sei();

	/* -----------------------------------------------------------------
	 * ZERO-BLOCKING COOPERATIVE SCHEDULER
	 * PID/Sync Read: 20 ms (FIRST), SoC/Avg: 50 ms, GUI: 100 ms (chunked <=1ms), Buzzer: async
	 * ----------------------------------------------------------------- */
	uint32_t last_telemetry_ms = 0u;
	uint32_t last_pid_ms = 0u;
	uint32_t last_gui_ms = 0u;
	uint16_t prev_pid_ticks = timer0_ticks_now_16();
	bool     has_prev_pid = false;

	for (;;) {
		uint32_t now = sys_millis();
		wdt_reset(); /* P10-SAFETY: reset watchdog each cooperative loop */

		/* Non-blocking TWI bus recovery step (one edge per pass when active) */
		twi_task();

		/* PID / Storage / Capacity Task FIRST: 20 ms fixed-phase with fresh synchronous samples */
		if ((uint32_t)(now - last_pid_ms) >= CONTROL_PERIOD_MS) {
			last_pid_ms += CONTROL_PERIOD_MS;
			if ((uint32_t)(now - last_pid_ms) >= CONTROL_PERIOD_MS) {
				last_pid_ms = now;
			}

			/* 19.2 kHz ticks: 20 ms = 384 ticks; +/-25% = [288, 480] ticks */
			uint16_t now_ticks = timer0_ticks_now_16();
			uint16_t dt_ticks = (uint16_t)(now_ticks - prev_pid_ticks);
			prev_pid_ticks = now_ticks;
			bool dt_ok = !has_prev_pid || (dt_ticks >= 288u && dt_ticks <= 480u);
			has_prev_pid = true;
			charging_set_tick_dt_ok(dt_ok);

			/* Read fresh READ_VBUS + READ_IIN before PID */
			refresh_samples(devices, samples, device_ready, sample_valid, sample_ticks);

			for (uint8_t ch = 0u; ch < INA233_CHANNEL_COUNT; ++ch) {
				if (g_channels[ch].top_state == STATE_FAULT || !sample_valid[ch]) {
					continue;
				}

				/* 192 ticks @ 19.2 kHz = 10.0 ms max sample age */
				uint16_t age_ticks = (uint16_t)(timer0_ticks_now_16() - sample_ticks[ch]);
				if (age_ticks > 192u) {
					continue;
				}

				uint16_t v_mv = samples[ch].bus_voltage_mv;
				int16_t i_ma = samples[ch].current_ma;
				uint32_t elapsed = Channel_GetCycleElapsedMs(ch);

				bool cycle_timeout = ((g_channels[ch].owner == MODE_OWNER_CHARGE
						|| g_channels[ch].owner == MODE_OWNER_STORAGE
						|| g_channels[ch].owner == MODE_OWNER_DISCHARGE)
					&& elapsed >= 21600000UL)
					|| (g_channels[ch].owner == MODE_OWNER_CAPACITY && elapsed >= 36000000UL); /* P10-SAFETY */
				if (cycle_timeout) {
					Channel_SetMode(ch, CH_MODE_OFF);
					charging_stop(ch);
					discharging_stop(ch);
					storage_stop(ch);
					capacity_stop(ch);
					g_channels[ch].owner = MODE_OWNER_NONE;
					g_channels[ch].fault_code = FAULT_TIMEOUT;
					g_channels[ch].top_state = STATE_FAULT;
					continue;
				}

				/* If idle and cell removed, reflect STATE_DISCONNECTED */
				if (g_channels[ch].owner == MODE_OWNER_NONE) {
					if (v_mv < BATT_PRESENCE_THRESHOLD_MV) {
						Channel_SetMode(ch, CH_MODE_OFF);
						g_channels[ch].fault_code = FAULT_OPEN;
						g_channels[ch].top_state = STATE_DISCONNECTED;
						g_channels[ch].cycle_elapsed_ms = 0u;
					} else if (g_channels[ch].top_state == STATE_DISCONNECTED) {
						g_channels[ch].fault_code = FAULT_NONE;
						g_channels[ch].top_state = STATE_IDLE;
					}
					continue;
				}

				switch (g_channels[ch].owner) {
				case MODE_OWNER_CHARGE:
					charging_control_step(ch, v_mv, i_ma);
					if (charging_is_done(ch)) {
						charging_stop(ch);
						channel_complete_mode(ch);
					}
					break;

				case MODE_OWNER_DISCHARGE:
					if ((uint32_t)(now - g_channels[ch].last_dsg_step_ms) >= DISCHARGE_PERIOD_MS) {
						g_channels[ch].last_dsg_step_ms = now;
						discharging_control_step(ch, v_mv, i_ma);
					}
					if (discharging_is_done(ch)) {
						discharging_stop(ch);
						channel_complete_mode(ch);
					}
					break;

				case MODE_OWNER_STORAGE:
					storage_advance(ch, v_mv, i_ma);
					if (storage_is_done(ch)) {
						storage_stop(ch);
						channel_complete_mode(ch);
					}
					break;

				case MODE_OWNER_CAPACITY:
					capacity_advance(ch, v_mv, i_ma, &devices[ch]);
					if (capacity_is_done(ch)) {
						capacity_stop(ch);
						channel_complete_mode(ch);
					}
					break;

				default:
					break;
				}
			}
		}

		/* 50 ms Telemetry Averaging & SoC Task (keeps Battery.c 50 ms Coulomb cadence) */
		if ((uint32_t)(now - last_telemetry_ms) >= TELEMETRY_PERIOD_MS) {
			last_telemetry_ms = now;
			for (uint8_t ch = 0u; ch < INA233_CHANNEL_COUNT; ++ch) {
				if (sample_valid[ch]) {
					update_current_average(ch, samples[ch].current_ma);
				}
			}
			Battery_UpdateSoC();
		}

		/* Encoder switch polling (single press / double press events) */
		encoder_event_t event = encoder_poll();
		if (event != ENCODER_EVENT_NONE) {
			oled_screen_handle_encoder_event(event);
		}

		/* Always poll rotary step navigation */
		oled_screen_handle_encoder_event(ENCODER_EVENT_NONE);

		/* Non-blocking OLED chunk flush (<= 0.6 ms per pass) */
		if (s_oled_ready) {
			(void)oled_screen_task();
		}

		/* GUI Rendering Task: 100 ms */
		if ((uint32_t)(now - last_gui_ms) >= GUI_PERIOD_MS) {
			last_gui_ms = now;
			bool alert_active = (INA233_ALERT_PIN & _BV(INA233_ALERT_BIT)) == 0u;
			if (s_oled_ready) {
				oled_screen_render(sample_valid, s_oled_samples, s_oled_current_ma,
					alert_active);
			}
		}

		/* Audio Buzzer / Melody Engine: async (ISR-driven countdown) */
		buzzer_task();
	}
}
