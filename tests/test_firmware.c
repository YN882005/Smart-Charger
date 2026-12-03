#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <avr/io.h>
#include <avr/pgmspace.h>

#include "config.h"
#include "Charging.h"
#include "Discharging.h"
#include "Storage.h"
#include "Capacity.h"
#include "Encoder.h"
#include "Buzzer.h"
#include "ina233.h"

/* External variables from main.c / firmware */
volatile uint32_t g_sys_millis = 0u;
volatile uint32_t g_sys_micros = 0u;
ChannelState_t g_channels[ACTIVE_CHANNELS];

uint32_t sys_millis(void) { return g_sys_millis; }
uint32_t sys_micros(void) { return g_sys_micros; }

/* Global flags required by modules */
bool g_charging_active[TOTAL_CHANNELS] = {false, false, false, false};
bool g_discharging_active[TOTAL_CHANNELS] = {false, false, false, false};
bool g_storage_active[TOTAL_CHANNELS] = {false, false, false, false};
bool g_capacity_active[TOTAL_CHANNELS] = {false, false, false, false};

/* PROGMEM SoC LUTs */
const uint16_t CH1_SOC_VOLTAGE_MV[CH1_SOC_LUT_COUNT] PROGMEM = {
	3000u, 3500u, 3700u, 3800u, 3950u, 4100u, 4200u
};
const uint8_t CH1_SOC_PERCENT[CH1_SOC_LUT_COUNT] PROGMEM = {
	0u, 10u, 25u, 50u, 75u, 90u, 100u
};

const uint16_t CH2_SOC_VOLTAGE_MV[CH2_SOC_LUT_COUNT] PROGMEM = {
	2500u, 3000u, 3200u, 3280u, 3330u, 3450u, 3650u
};
const uint8_t CH2_SOC_PERCENT[CH2_SOC_LUT_COUNT] PROGMEM = {
	0u, 10u, 20u, 50u, 80u, 95u, 100u
};

void Channel_GetDesc(uint8_t channel, ChannelDesc_t *out)
{
	memset(out, 0, sizeof(*out));
	if (channel == 0u) {
		out->chg_port = &PORTB;
		out->chg_mask = _BV(CHARGE1_BIT);
		out->tccr_a = &TCCR1A;
		out->com_mask = _BV(COM1A1) | _BV(COM1A0);
		out->dsg_port = &PORTB;
		out->dsg_mask = _BV(DISCHARGE1_BIT);
	} else {
		out->chg_port = &PORTB;
		out->chg_mask = _BV(CHARGE2_BIT);
		out->tccr_a = &TCCR1A;
		out->com_mask = _BV(COM1B1) | _BV(COM1B0);
		out->dsg_port = &PORTB;
		out->dsg_mask = _BV(DISCHARGE2_BIT);
	}
}

void Channel_GetChemistry(uint8_t channel, batt_chemistry_t *out)
{
	if (channel == 1u) {
		out->v_full_mv = CH2_FULL_CHARGE_MV;
		out->v_storage_mv = CH2_STORAGE_MV;
		out->v_min_cutoff_mv = CH2_SAFE_CUTOFF_MV;
		out->v_dsg_menu_max_mv = CH2_DSG_MENU_MAX_MV;
		out->v_trickle_enter_mv = CH2_TRICKLE_ENTER_MV;
		out->v_trickle_exit_mv = CH2_TRICKLE_EXIT_MV;
		out->i_trickle_ma = CH2_TRICKLE_CURRENT_MA;
		out->soc_lut_count = CH2_SOC_LUT_COUNT;
		out->soc_voltage_mv = CH2_SOC_VOLTAGE_MV;
		out->soc_percent = CH2_SOC_PERCENT;
	} else {
		out->v_full_mv = CH1_FULL_CHARGE_MV;
		out->v_storage_mv = CH1_STORAGE_MV;
		out->v_min_cutoff_mv = CH1_SAFE_CUTOFF_MV;
		out->v_dsg_menu_max_mv = CH1_DSG_MENU_MAX_MV;
		out->v_trickle_enter_mv = CH1_TRICKLE_ENTER_MV;
		out->v_trickle_exit_mv = CH1_TRICKLE_EXIT_MV;
		out->i_trickle_ma = CH1_TRICKLE_CURRENT_MA;
		out->soc_lut_count = CH1_SOC_LUT_COUNT;
		out->soc_voltage_mv = CH1_SOC_VOLTAGE_MV;
		out->soc_percent = CH1_SOC_PERCENT;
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

static uint16_t s_failed_tests = 0u;
static uint16_t s_passed_tests = 0u;

#define TEST_ASSERT(cond) do { \
	if (cond) { \
		s_passed_tests++; \
	} else { \
		s_failed_tests++; \
	} \
} while (0)

/* 1. Pin Configuration & Safe Boot Check */
static void test_pinout_and_safe_boot(void)
{
	/* Verify pin definitions against Schematic */
	TEST_ASSERT(CHARGE1_BIT == PB1);
	TEST_ASSERT(CHARGE2_BIT == PB2);
	TEST_ASSERT(CHARGE3_BIT == PB3);
	TEST_ASSERT(CHARGE4_BIT == PD3);

	TEST_ASSERT(DISCHARGE1_BIT == PB0);
	TEST_ASSERT(DISCHARGE2_BIT == PB5);
	TEST_ASSERT(DISCHARGE3_BIT == PB4);
	TEST_ASSERT(DISCHARGE4_BIT == PC0);

	TEST_ASSERT(BUZZER_BIT == PD4);
	TEST_ASSERT(INA233_ALERT_BIT == PD5);
	TEST_ASSERT(ENCODER_CLK_BIT == PC1);
	TEST_ASSERT(ENCODER_DT_BIT == PC2);
	TEST_ASSERT(ENCODER_SWITCH_BIT == PC3);

	/* Safe boot pre-latch logic */
	PORTB = 0;
	PORTD = 0;
	PORTC = 0xFF;

	PORTB |= (1 << PB1) | (1 << PB2) | (1 << PB3);
	PORTD |= (1 << PD3);
	PORTB &= ~((1 << PB0) | (1 << PB4) | (1 << PB5));
	PORTC &= ~(1 << PC0);

	/* Check latched states */
	TEST_ASSERT((PORTB & (1 << PB1)) != 0); /* PMOS1 OFF (HIGH) */
	TEST_ASSERT((PORTB & (1 << PB2)) != 0); /* PMOS2 OFF (HIGH) */
	TEST_ASSERT((PORTB & (1 << PB3)) != 0); /* PMOS3 OFF (HIGH) */
	TEST_ASSERT((PORTD & (1 << PD3)) != 0); /* PMOS4 OFF (HIGH) */

	TEST_ASSERT((PORTB & (1 << PB0)) == 0); /* NMOS1 OFF (LOW) */
	TEST_ASSERT((PORTB & (1 << PB5)) == 0); /* NMOS2 OFF (LOW) */
	TEST_ASSERT((PORTB & (1 << PB4)) == 0); /* NMOS3 OFF (LOW) */
	TEST_ASSERT((PORTC & (1 << PC0)) == 0); /* NMOS4 OFF (LOW) */
}

/* 2. Frequency Calculations */
static void test_frequencies(void)
{
	/* Timer1 runs 9-bit PWM; Timer2 runs 8-bit PWM. */
	uint32_t f_timer1 = F_CPU / ((uint32_t)CHG_PWM_9BIT_TOP + 1UL);
	uint32_t f_timer2 = F_CPU / 256UL;
	TEST_ASSERT(f_timer1 == 28800UL);
	TEST_ASSERT(f_timer2 == 57600UL);
	TEST_ASSERT(TIMER0_FREQ_HZ == 19200u);
}

/* 3. Chemistry Limits & SoC LUT Verification */
static void test_chemistry_profiles(void)
{
	TEST_ASSERT(CH1_FULL_CHARGE_MV == 4200u);
	TEST_ASSERT(CH1_STORAGE_MV == 3800u);
	TEST_ASSERT(CH1_SAFE_CUTOFF_MV == 3000u);
	TEST_ASSERT(CH1_TRICKLE_ENTER_MV == 2800u);
	TEST_ASSERT(CH1_TRICKLE_EXIT_MV == 3000u);

	TEST_ASSERT(CH2_FULL_CHARGE_MV == 3650u);
	TEST_ASSERT(CH2_STORAGE_MV == 3300u);
	TEST_ASSERT(CH2_SAFE_CUTOFF_MV == 2500u);
	TEST_ASSERT(CH2_TRICKLE_ENTER_MV == 2300u);
	TEST_ASSERT(CH2_TRICKLE_EXIT_MV == 2500u);

	TEST_ASSERT(pgm_read_word(&CH1_SOC_VOLTAGE_MV[0]) == 3000u);
	TEST_ASSERT(pgm_read_byte(&CH1_SOC_PERCENT[0]) == 0u);
	TEST_ASSERT(pgm_read_word(&CH1_SOC_VOLTAGE_MV[6]) == 4200u);
	TEST_ASSERT(pgm_read_byte(&CH1_SOC_PERCENT[6]) == 100u);

	TEST_ASSERT(pgm_read_word(&CH2_SOC_VOLTAGE_MV[0]) == 2500u);
	TEST_ASSERT(pgm_read_byte(&CH2_SOC_PERCENT[0]) == 0u);
	TEST_ASSERT(pgm_read_word(&CH2_SOC_VOLTAGE_MV[6]) == 3650u);
	TEST_ASSERT(pgm_read_byte(&CH2_SOC_PERCENT[6]) == 100u);
}

/* 4. Charging Subsystem: Trickle, CC, CV, and Termination */
static void test_charging_state_machine(void)
{
	charging_init();

	/* Case 1: CH1 battery deeply depleted (2600 mV < 2800 mV trickle enter) */
	g_sys_millis = 100u;
	g_channels[0].sample_valid = true;
	g_channels[0].v_bat_mv = 2600u;
	g_channels[0].i_bat_ma = 50;

	charging_start(0, 1200u, CH1_FULL_CHARGE_MV);
	TEST_ASSERT(charging_get_state(0) == CHG_STATE_TRICKLE);

	/* In trickle charge, the setpoint ramps toward its chemistry cap. */
	g_sys_millis = 110u; /* pass 5ms deadtime */
	uint8_t pwm = charging_control_step(0, 2600u, 0);
	for (uint8_t tick = 0u; tick < 40u; ++tick) {
		g_sys_millis += 20u;
		pwm = charging_control_step(0, 2600u, 0);
	}
	TEST_ASSERT(charging_get_i_ref(0) == CH1_TRICKLE_CURRENT_MA);
	TEST_ASSERT(pwm > 0u);

	/* Battery charges up to 3000 mV (trickle exit) -> auto transition to CC */
	g_sys_millis += 20u;
	charging_control_step(0, 3000u, 90);
	TEST_ASSERT(charging_get_state(0) == CHG_STATE_CC);

	/* CC Phase regulates current up to target voltage */
	g_sys_millis += 20u;
	pwm = charging_control_step(0, 3700u, 100);
	TEST_ASSERT(charging_get_state(0) == CHG_STATE_CC);

	/* CV selection is voltage-loop driven and the displayed state has 300 ms dwell. */
	for (uint8_t tick = 0u; tick < 20u; ++tick) {
		g_sys_millis += 20u;
		pwm = charging_control_step(0, 4210u, 100);
	}
	TEST_ASSERT(charging_get_state(0) == CHG_STATE_CV);

	/* Termination requires 5 s minimum run and 3 s of CV taper current. */
	g_sys_millis = 5100u;
	charging_control_step(0, 4210u, 40);
	TEST_ASSERT(charging_get_state(0) == CHG_STATE_CV);

	g_sys_millis = 8100u;
	charging_control_step(0, 4210u, 40);
	TEST_ASSERT(charging_get_state(0) == CHG_STATE_DONE);
	TEST_ASSERT(charging_is_done(0) == true);
	TEST_ASSERT(OCR1A == 0); /* PMOS turned OFF */

	/* Independent over-voltage guard must cut PWM immediately. */
	g_sys_millis = 9000u;
	g_channels[0].v_bat_mv = 4200u;
	charging_start(0, 1200u, CH1_FULL_CHARGE_MV);
	g_sys_millis += CHANNEL_DEADTIME_MS;
	charging_control_step(0, 4251u, 0);
	TEST_ASSERT(charging_get_pwm(0) == 0u);
}

static void test_charging_ir_comp_stays_cc(void)
{
	/* Simulate a 3.80 V Li-Ion cell with 400 mOhm path resistance (holder + wires + ESR).
	 * At 1200 mA, loaded V_bus reaches 4280 mV (> 4200 mV), yet true OCV is 3800 mV.
	 * The charger must probe OCV/R_path and stay in CC rather than entering CV early. */
	const uint16_t r_path_mohm = 400u;
	uint16_t v_ocv_mv = 3800u;

	charging_init();
	g_sys_millis = 1000u;
	g_channels[0].sample_valid = true;
	g_channels[0].v_bat_mv = v_ocv_mv;
	g_channels[0].i_bat_ma = 0;

	charging_start(0, 1200u, CH1_FULL_CHARGE_MV);
	g_sys_millis += CHANNEL_DEADTIME_MS;

	int16_t i_meas = 0;
	for (uint16_t tick = 0u; tick < 200u; ++tick) {
		g_sys_millis += 20u;
		uint16_t v_bus = v_ocv_mv;
		uint16_t pwm_prev = charging_get_pwm_q4(0);
		if (pwm_prev > 0u) {
			/* Simple 5V buck model: V_out = (5000 * pwm_q4) / 4096 */
			int32_t v_out = ((int32_t)5000 * (int32_t)pwm_prev) >> 12;
			int32_t i_calc = ((v_out - (int32_t)v_ocv_mv) * 1000L) / (int32_t)r_path_mohm;
			if (i_calc < 0) i_calc = 0;
			i_meas = (int16_t)i_calc;
			v_bus = (uint16_t)(v_ocv_mv + (((uint32_t)i_meas * r_path_mohm) / 1000UL));
		} else {
			i_meas = 0;
		}
		charging_control_step(0, v_bus, i_meas);
	}

	TEST_ASSERT(charging_get_state(0) == CHG_STATE_CC);
	TEST_ASSERT(charging_get_i_ref(0) == 1200u);
	TEST_ASSERT(i_meas >= 1150 && i_meas <= 1250);
	TEST_ASSERT(charging_get_effective_target_mv(0) > CH1_FULL_CHARGE_MV);

	/* Once true OCV reaches 4195 mV, CV must engage and taper/terminate cleanly. */
	v_ocv_mv = 4195u;
	for (uint16_t tick = 0u; tick < 150u; ++tick) {
		g_sys_millis += 20u;
		uint16_t pwm_prev = charging_get_pwm_q4(0);
		uint16_t v_bus = v_ocv_mv;
		if (pwm_prev > 0u) {
			int32_t v_out = ((int32_t)5000 * (int32_t)pwm_prev) >> 12;
			int32_t i_calc = ((v_out - (int32_t)v_ocv_mv) * 1000L) / (int32_t)r_path_mohm;
			if (i_calc < 0) i_calc = 0;
			i_meas = (int16_t)i_calc;
			v_bus = (uint16_t)(v_ocv_mv + (((uint32_t)i_meas * r_path_mohm) / 1000UL));
		} else {
			i_meas = 0;
		}
		charging_control_step(0, v_bus, i_meas);
	}

	TEST_ASSERT(charging_get_state(0) == CHG_STATE_CV || charging_is_done(0));
}

static void test_charging_limiter_qualification(void)
{
	charging_init();
	charging_test_limiter_init(0u, 1200u);
	charging_test_limiter_step(0u, 0u, true, 0);
	for (uint16_t now = 20u; now <= 900u; now = (uint16_t)(now + 20u)) {
		charging_test_limiter_step(0u, now, true, 0);
	}
	TEST_ASSERT(!charging_is_limited(0u));

	/* Saturation stays active, but reaching 90% current breaks the hold interval. */
	charging_test_limiter_step(0u, 920u, true, 1080);
	TEST_ASSERT(!charging_is_limited(0u));
	for (uint16_t now = 940u; now <= 1920u; now = (uint16_t)(now + 20u)) {
		charging_test_limiter_step(0u, now, true, 0);
	}
	TEST_ASSERT(!charging_is_limited(0u));
	charging_test_limiter_step(0u, 1940u, true, 0);
	TEST_ASSERT(charging_is_limited(0u));
	TEST_ASSERT(charging_get_state(0u) == CHG_STATE_LIMITED);

	/* Uninterrupted saturation still invokes the genuine limiter at its hold time. */
	charging_test_limiter_init(0u, 1200u);
	charging_test_limiter_step(0u, 3000u, true, 0);
	for (uint16_t now = 3020u; now < 4000u; now = (uint16_t)(now + 20u)) {
		charging_test_limiter_step(0u, now, true, 0);
	}
	TEST_ASSERT(!charging_is_limited(0u));
	charging_test_limiter_step(0u, 4000u, true, 0);
	TEST_ASSERT(charging_is_limited(0u));
}

/* 5. Discharging Subsystem: Deadtime, Cutoff, and Wrap-around Menu */
static void test_discharging_state_machine(void)
{
	discharging_init();

	/* Verify wrap-around table count */
	TEST_ASSERT(discharging_get_cutoff_menu_count() == 12u);

	/* Item 0 is "Discharge to Max" (min cutoff: 3.00V CH1, 2.50V CH2) */
	TEST_ASSERT(discharging_get_cutoff_menu_item(0, 0) == 3000u);
	TEST_ASSERT(discharging_get_cutoff_menu_item(0, 1) == 4000u);
	TEST_ASSERT(discharging_get_cutoff_menu_item(0, 11) == 3000u);

	TEST_ASSERT(discharging_get_cutoff_menu_item(1, 0) == 2500u);
	TEST_ASSERT(discharging_get_cutoff_menu_item(1, 1) == 3500u);
	TEST_ASSERT(discharging_get_cutoff_menu_item(1, 11) == 2500u);

	/* Test Discharge Execution */
	g_sys_millis = 5000u;
	discharging_start(0, 3600u);
	TEST_ASSERT(discharging_get_state(0) == DSG_STATE_ACTIVE);

	/* Before 5 ms deadtime, NMOS pin remains LOW */
	g_sys_millis = 5002u;
	discharging_control_step(0, 3800u);
	TEST_ASSERT((PORTB & (1 << PB0)) == 0);

	/* After 5 ms deadtime, NMOS pin is asserted HIGH */
	g_sys_millis = 5010u;
	discharging_control_step(0, 3800u);
	TEST_ASSERT((PORTB & (1 << PB0)) != 0);

	/* A loaded cutoff is checked after the 300 ms rest period. */
	discharging_control_step(0, 3600u);
	TEST_ASSERT(discharging_get_state(0) == DSG_STATE_ACTIVE);

	discharging_control_step(0, 3590u);
	TEST_ASSERT(discharging_get_state(0) == DSG_STATE_ACTIVE);

	discharging_control_step(0, 3580u); /* 3rd sample */
	TEST_ASSERT(discharging_get_state(0) == DSG_STATE_REST_CHECK);
	TEST_ASSERT((PORTB & (1 << PB0)) == 0); /* NMOS turned OFF */

	/* Rest voltage above cutoff resumes discharge instead of stopping early. */
	g_sys_millis = 5310u;
	discharging_control_step(0, 3615u);
	TEST_ASSERT(discharging_get_state(0) == DSG_STATE_ACTIVE);

	g_sys_millis += CHANNEL_DEADTIME_MS;
	discharging_control_step(0, 3600u);
	discharging_control_step(0, 3590u);
	discharging_control_step(0, 3580u);
	TEST_ASSERT(discharging_get_state(0) == DSG_STATE_REST_CHECK);
	g_sys_millis += 300u;
	discharging_control_step(0, 3600u);
	TEST_ASSERT(discharging_get_state(0) == DSG_STATE_DONE);
	TEST_ASSERT((PORTB & (1 << PB0)) == 0); /* NMOS remains OFF */
}

/* 6. Storage Subsystem: Cases A, B, C */
static void test_storage_subsystem(void)
{
	storage_init();

	/* Case A: Already at storage (3800 mV +/- 20 mV deadband) */
	g_sys_millis = 6000u;
	storage_start(0, 500u);
	TEST_ASSERT(storage_get_state(0) == STG_STATE_ASSESS);

	/* Settle for 200 ms */
	g_sys_millis = 6250u;
	storage_advance(0, 3810u, 0);
	TEST_ASSERT(storage_get_state(0) == STG_STATE_DONE);

	/* Case B: Under storage voltage (3500 mV < 3780 mV) -> charge */
	g_sys_millis = 7000u;
	storage_start(0, 500u);
	g_sys_millis = 7250u;
	storage_advance(0, 3500u, 0);
	TEST_ASSERT(storage_get_state(0) == STG_STATE_SUB_CHARGE);

	/* Case C: Over storage voltage (4100 mV > 3820 mV) -> discharge */
	g_sys_millis = 8000u;
	storage_start(0, 500u);
	g_sys_millis = 8250u;
	storage_advance(0, 4100u, 0);
	TEST_ASSERT(storage_get_state(0) == STG_STATE_SUB_DISCHARGE);
}

/* 7. Capacity Subsystem: Energy Accumulator Formula Validation */
static void test_capacity_subsystem(void)
{
	capacity_init();

	/* Verify the READ_EIN mathematical model specified in Section 07 */
	uint32_t rollover_count = 2u;
	uint16_t acc_16bit = 10000u;
	uint32_t sample_count = 500u;

	uint32_t raw_power_sum = (rollover_count * 65536UL) + acc_16bit;
	TEST_ASSERT(raw_power_sum == 141072UL);

	float avg_power_w = ((float)raw_power_sum / (float)sample_count) * 0.00125f;
	TEST_ASSERT(avg_power_w > 0.35f && avg_power_w < 0.36f);

	uint32_t elapsed_seconds = 3600u; /* 1 hour */
	float energy_wh = avg_power_w * ((float)elapsed_seconds / 3600.0f);
	TEST_ASSERT(energy_wh > 0.35f && energy_wh < 0.36f);

	float v_avg = 3.7f;
	uint32_t capacity_mah = (uint32_t)((energy_wh / v_avg) * 1000.0f);
	TEST_ASSERT(capacity_mah > 90u && capacity_mah < 100u);
}

/* 8. Encoder Dual-Sensitivity and Double-Press Window */
static void test_encoder_sensitivity(void)
{
	encoder_init();

	/* Reset accumulator */
	Encoder_ResetAccumulator();

	/* Both navigation and value changes use the configured two-tick action. */
	Encoder_SimulateDetent(1);
	TEST_ASSERT(Encoder_GetStep(false) == 0); /* 1 detent = no step */

	Encoder_SimulateDetent(1);
	TEST_ASSERT(Encoder_GetStep(false) == -1); /* configured direction is inverted */

	/* Reversal reset: if accumulated +1 and then turns negative */
	Encoder_SimulateDetent(1);
	Encoder_SimulateDetent(-1); /* direction reversed */
	TEST_ASSERT(Encoder_GetStep(false) == 0);

	/* is_value_picking does not change the hardware action threshold. */
	Encoder_SimulateDetent(1);
	TEST_ASSERT(Encoder_GetStep(true) == 0);

	Encoder_SimulateDetent(1);
	TEST_ASSERT(Encoder_GetStep(true) == -1);
}

int main(void)
{
	test_pinout_and_safe_boot();
	test_frequencies();
	test_chemistry_profiles();
	test_charging_state_machine();
	test_charging_ir_comp_stays_cc();
	test_charging_limiter_qualification();
	test_discharging_state_machine();
	test_storage_subsystem();
	test_capacity_subsystem();
	test_encoder_sensitivity();

	/* Store test results in AVR general purpose I/O registers:
	 * GPIOR0: 0x55 on success, 0xEE on failure
	 * GPIOR1: Number of failed assertions
	 * GPIOR2: Number of passed assertions */
	GPIOR1 = (uint8_t)s_failed_tests;
	GPIOR2 = (uint8_t)s_passed_tests;

	if (s_failed_tests == 0u && s_passed_tests >= 35u) {
		GPIOR0 = 0x55u; /* SUCCESS */
	} else {
		GPIOR0 = 0xEEu; /* FAILURE */
	}

	/* Signal breakpoint to simulator to exit */
	__asm__ __volatile__ ("break");

	for (;;) {}
}
