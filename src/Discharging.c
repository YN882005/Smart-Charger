#include "Discharging.h"

#include <avr/io.h>
#include <avr/pgmspace.h>

#include "config.h"

#define DISCHARGE_PORTB_MASK \
	(_BV(DISCHARGE1_BIT) | _BV(DISCHARGE2_BIT) | _BV(DISCHARGE3_BIT))

static discharging_state_t dsg_state[ACTIVE_CHANNELS];
static uint16_t dsg_cutoff_voltage_mv[ACTIVE_CHANNELS];
static uint8_t  dsg_below_cutoff_count[ACTIVE_CHANNELS];
static bool     dsg_hard_floor_hit[ACTIVE_CHANNELS];
static uint32_t dsg_rest_start_ms[ACTIVE_CHANNELS];
static uint32_t dsg_last_ui_probe_ms[ACTIVE_CHANNELS];
static uint32_t dsg_ui_probe_start_ms[ACTIVE_CHANNELS];
static uint16_t dsg_ui_ocv_mv[ACTIVE_CHANNELS];
static bool     dsg_ui_probe_active[ACTIVE_CHANNELS];
static bool     dsg_ui_ocv_valid[ACTIVE_CHANNELS];

void discharging_init(void)
{
	uint8_t ch;

	for (ch = 0u; ch < TOTAL_CHANNELS; ++ch) {
		Channel_SetMode(ch, CH_MODE_OFF);
	}
	for (ch = 0u; ch < ACTIVE_CHANNELS; ++ch) {
		dsg_state[ch] = DSG_STATE_IDLE;
		dsg_cutoff_voltage_mv[ch] = 0u;
		dsg_below_cutoff_count[ch] = 0u;
		dsg_hard_floor_hit[ch] = false;
		dsg_rest_start_ms[ch] = 0u;
		dsg_last_ui_probe_ms[ch] = 0u;
		dsg_ui_probe_start_ms[ch] = 0u;
		dsg_ui_ocv_mv[ch] = 0u;
		dsg_ui_probe_active[ch] = false;
		dsg_ui_ocv_valid[ch] = false;
	}
}

void discharging_start(uint8_t channel, uint16_t cutoff_voltage_mv)
{
	if (channel >= ACTIVE_CHANNELS) {
		return;
	}

	/* Strict safety interlock via Channel_SetMode: force all FETs OFF and arm >= 5 ms dead-time */
	Channel_SetMode(channel, CH_MODE_OFF);
	Channel_SetMode(channel, CH_MODE_DISCHARGE);

	dsg_cutoff_voltage_mv[channel] = cutoff_voltage_mv;
	dsg_below_cutoff_count[channel] = 0u;
	dsg_hard_floor_hit[channel] = false;
	dsg_rest_start_ms[channel] = 0u;
	dsg_last_ui_probe_ms[channel] = sys_millis();
	dsg_ui_probe_start_ms[channel] = 0u;
	dsg_ui_ocv_mv[channel] = 0u;
	dsg_ui_probe_active[channel] = false;
	dsg_ui_ocv_valid[channel] = false;
	dsg_state[channel] = DSG_STATE_ACTIVE;
}

void discharging_stop(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return;
	}

	Channel_SetMode(channel, CH_MODE_OFF);
	dsg_state[channel] = DSG_STATE_IDLE;
	dsg_below_cutoff_count[channel] = 0u;
	dsg_hard_floor_hit[channel] = false;
	dsg_rest_start_ms[channel] = 0u;
	dsg_ui_probe_active[channel] = false;
	dsg_ui_ocv_valid[channel] = false;
	dsg_ui_ocv_mv[channel] = 0u;
}

void discharging_task(void)
{
	/* Handled cooperatively via discharging_control_step */
}

discharging_state_t discharging_get_state(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return DSG_STATE_IDLE;
	}
	return dsg_state[channel];
}

bool discharging_is_active(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return false;
	}
	return dsg_state[channel] == DSG_STATE_ACTIVE
		|| dsg_state[channel] == DSG_STATE_REST_CHECK;
}

bool discharging_is_done(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return false;
	}
	return dsg_state[channel] == DSG_STATE_DONE;
}

bool discharging_outputs_are_safe(void)
{
	return (PORTB & DISCHARGE_PORTB_MASK) == 0u
		&& (PORTC & _BV(DISCHARGE4_BIT)) == 0u;
}

bool discharging_get_ui_ocv_mv(uint8_t channel, uint16_t *ocv_mv)
{
	if (channel >= ACTIVE_CHANNELS || ocv_mv == 0
		|| !dsg_ui_ocv_valid[channel]) {
		return false;
	}
	*ocv_mv = dsg_ui_ocv_mv[channel];
	return true;
}

bool discharging_ui_probe_active(uint8_t channel)
{
	return channel < ACTIVE_CHANNELS && dsg_ui_probe_active[channel];
}

uint16_t discharging_get_cutoff_menu_item(uint8_t channel, uint8_t index)
{
	if (channel >= ACTIVE_CHANNELS || index >= DSG_CUTOFF_MAX_ITEMS) {
		return 0u;
	}

	batt_chemistry_t chem;
	Channel_GetChemistry(channel, &chem);

	if (index == 0u) {
		return chem.v_min_cutoff_mv;
	}
	uint16_t step_mv = (uint16_t)(index - 1u) * DSG_CUTOFF_STEP_MV;
	if (step_mv >= chem.v_dsg_menu_max_mv || (chem.v_dsg_menu_max_mv - step_mv) < chem.v_min_cutoff_mv) {
		return chem.v_min_cutoff_mv;
	}
	return chem.v_dsg_menu_max_mv - step_mv;
}

uint8_t discharging_get_cutoff_menu_count(void)
{
	return DSG_CUTOFF_MAX_ITEMS;
}

/* Estimate open-circuit voltage from the loaded measurement.
 * During discharge i_bat_ma < 0, so |i| * R is added back to the terminal voltage. */
static uint16_t estimate_ocv_mv(uint16_t v_bat_mv, int16_t i_bat_ma, uint16_t r_mohm)
{
	int32_t i_abs = (i_bat_ma < 0) ? -(int32_t)i_bat_ma : (int32_t)i_bat_ma;
	uint32_t ir_uv = (uint32_t)i_abs * (uint32_t)r_mohm; /* uV */
	uint32_t v = (uint32_t)v_bat_mv + (ir_uv / 1000UL);
	return (v > 65535UL) ? 65535U : (uint16_t)v;
}

/* 50 ms discharge control step */
bool discharging_control_step(uint8_t channel, uint16_t v_bat_mv, int16_t i_bat_ma)
{
	if (channel >= ACTIVE_CHANNELS) {
		return false;
	}

	batt_chemistry_t chem;
	Channel_GetChemistry(channel, &chem);
	uint32_t now = sys_millis();

	uint16_t cutoff = dsg_cutoff_voltage_mv[channel];
	uint16_t abs_min = (chem.v_min_cutoff_mv > DSG_ABS_MIN_DROP_MV)
		? (uint16_t)(chem.v_min_cutoff_mv - DSG_ABS_MIN_DROP_MV) : 0u;
	if (cutoff == 0u) {
		cutoff = chem.v_min_cutoff_mv;
	} else if (cutoff < abs_min) {
		cutoff = abs_min;
	}

	uint16_t r_mohm = (chem.v_full_mv == CH2_FULL_CHARGE_MV)
		? R_INT_MOHM_LIFEPO4 : R_INT_MOHM_LIION;
	uint16_t v_ocv_est = estimate_ocv_mv(v_bat_mv, i_bat_ma, r_mohm);

	if (dsg_state[channel] == DSG_STATE_REST_CHECK) {
		if ((int32_t)(now - dsg_rest_start_ms[channel])
			>= (int32_t)UI_OCV_PROBE_SETTLE_MS) {
			dsg_ui_ocv_mv[channel] = v_bat_mv;
			dsg_last_ui_probe_ms[channel] = now;
			dsg_ui_ocv_valid[channel] = true;
		}
		if ((int32_t)(now - dsg_rest_start_ms[channel]) < (int32_t)DSG_REST_MS) {
			return true;
		}
		/* Rest complete: use the recovered terminal voltage at near-zero current. */
		if (dsg_hard_floor_hit[channel] || v_bat_mv <= cutoff) {
			dsg_state[channel] = DSG_STATE_DONE;
			return false;
		}
		/* Cell recovered above cutoff — resume. Reset counters so we discharge
		 * continuously for another confirmation window before checking again. */
		dsg_hard_floor_hit[channel] = false;
		dsg_below_cutoff_count[channel] = 0u;
		dsg_state[channel] = DSG_STATE_ACTIVE;
		(void)Channel_SetMode(channel, CH_MODE_DISCHARGE);
		return true;
	}

	if (dsg_state[channel] != DSG_STATE_ACTIVE) {
		return false;
	}

	uint16_t floor_base = (cutoff < chem.v_min_cutoff_mv) ? cutoff : chem.v_min_cutoff_mv;
	uint16_t hard_floor = (floor_base > DSG_HARD_FLOOR_DROP_MV)
		? (uint16_t)(floor_base - DSG_HARD_FLOOR_DROP_MV) : 0u;

	if (g_channels[channel].owner == MODE_OWNER_DISCHARGE
		|| g_channels[channel].owner == MODE_OWNER_STORAGE
		|| g_channels[channel].owner == MODE_OWNER_CAPACITY) {
		if (dsg_ui_probe_active[channel]) {
			Channel_SetMode(channel, CH_MODE_OFF);
			if ((int32_t)(now - dsg_ui_probe_start_ms[channel])
				< (int32_t)UI_OCV_PROBE_HOLD_MS) {
				return true;
			}
			dsg_ui_ocv_mv[channel] = v_bat_mv;
			dsg_ui_ocv_valid[channel] = true;
			dsg_ui_probe_active[channel] = false;
			if (v_bat_mv < hard_floor) {
				dsg_hard_floor_hit[channel] = true;
				dsg_state[channel] = DSG_STATE_REST_CHECK;
				dsg_rest_start_ms[channel] = now;
				dsg_below_cutoff_count[channel] = 0u;
				return true;
			}
			(void)Channel_SetMode(channel, CH_MODE_DISCHARGE);
			return true;
		}
	} else {
		dsg_ui_probe_active[channel] = false;
		dsg_last_ui_probe_ms[channel] = now;
	}

	/* Re-arm only through the shared interlock/dead-time helper. */
	if (!Channel_SetMode(channel, CH_MODE_DISCHARGE)) {
		return true;
	}

	/* Hard safety floor (raw loaded voltage): triggers an immediate rest-check
	 * even if IR compensation thinks we're fine. This catches gross R_int misestimates. */
	if (v_bat_mv < hard_floor) {
		dsg_hard_floor_hit[channel] = true;
		dsg_state[channel] = DSG_STATE_REST_CHECK;
		dsg_rest_start_ms[channel] = now;
		dsg_below_cutoff_count[channel] = 0u;
		Channel_SetMode(channel, CH_MODE_OFF);
		return true;
	}

	/* Soft cutoff on IR-compensated OCV. Loaded dips of 100–200 mV no longer
	 * trigger a premature rest cycle — we only stop when the *unloaded* estimate
	 * reaches cutoff for the 1200 ms confirmation window. */
	if (v_ocv_est <= cutoff) {
		if (dsg_below_cutoff_count[channel] < DSG_CUTOFF_CONFIRM_SAMPLES) {
			dsg_below_cutoff_count[channel]++;
		}
		if (dsg_below_cutoff_count[channel] >= DSG_CUTOFF_CONFIRM_SAMPLES) {
			Channel_SetMode(channel, CH_MODE_OFF);
			dsg_state[channel] = DSG_STATE_REST_CHECK;
			dsg_rest_start_ms[channel] = now;
			dsg_hard_floor_hit[channel] = false;
			return true;
		}
	} else {
		dsg_below_cutoff_count[channel] = 0u;
	}

	if ((g_channels[channel].owner == MODE_OWNER_DISCHARGE
			|| g_channels[channel].owner == MODE_OWNER_STORAGE
			|| g_channels[channel].owner == MODE_OWNER_CAPACITY)
		&& (uint32_t)(now - dsg_last_ui_probe_ms[channel]) >= UI_OCV_PROBE_INTERVAL_MS) {
		dsg_ui_probe_start_ms[channel] = now;
		dsg_last_ui_probe_ms[channel] = now;
		dsg_ui_probe_active[channel] = true;
		Channel_SetMode(channel, CH_MODE_OFF);
	}

	return true;
}