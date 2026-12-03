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

/* 50 ms discharge control step */
bool discharging_control_step(uint8_t channel, uint16_t v_bat_mv)
{
	if (channel >= ACTIVE_CHANNELS) {
		return false;
	}

	batt_chemistry_t chem;
	Channel_GetChemistry(channel, &chem);
	uint16_t cutoff = dsg_cutoff_voltage_mv[channel];
	uint16_t abs_min = (chem.v_min_cutoff_mv > DSG_ABS_MIN_DROP_MV)
		? (uint16_t)(chem.v_min_cutoff_mv - DSG_ABS_MIN_DROP_MV) : 0u;
	if (cutoff == 0u) {
		cutoff = chem.v_min_cutoff_mv;
	} else if (cutoff < abs_min) {
		cutoff = abs_min;
	}

	if (dsg_state[channel] == DSG_STATE_REST_CHECK) {
		if ((uint32_t)(sys_millis() - dsg_rest_start_ms[channel]) < DSG_REST_MS) {
			return true;
		}
		if (dsg_hard_floor_hit[channel]
			|| v_bat_mv <= cutoff) {
			dsg_state[channel] = DSG_STATE_DONE;
			return false;
		}
		dsg_hard_floor_hit[channel] = false;
		dsg_below_cutoff_count[channel] = 0u;
		dsg_state[channel] = DSG_STATE_ACTIVE;
		(void)Channel_SetMode(channel, CH_MODE_DISCHARGE);
		return true;
	}

	if (dsg_state[channel] != DSG_STATE_ACTIVE) {
		return false;
	}

	/* Re-arm only through the shared interlock/dead-time helper. */
	if (!Channel_SetMode(channel, CH_MODE_DISCHARGE)) {
		return true;
	}

	/* Hard floor sits 150 mV below the lower of the chemistry minimum and the requested cutoff */
	uint16_t floor_base = (cutoff < chem.v_min_cutoff_mv) ? cutoff : chem.v_min_cutoff_mv;
	uint16_t hard_floor = (floor_base > 150u) ? (uint16_t)(floor_base - 150u) : 0u;
	if (v_bat_mv < hard_floor) {
		dsg_hard_floor_hit[channel] = true;
		dsg_state[channel] = DSG_STATE_REST_CHECK;
		dsg_rest_start_ms[channel] = sys_millis();
		dsg_below_cutoff_count[channel] = 0u;
		Channel_SetMode(channel, CH_MODE_OFF);
		return true;
	}

	/* Confirm a loaded cutoff with a 300 ms unloaded OCV sample. */
	if (v_bat_mv <= cutoff) {
		if (dsg_below_cutoff_count[channel] < 3u) {
			dsg_below_cutoff_count[channel]++;
		}
		if (dsg_below_cutoff_count[channel] >= 3u) {
			Channel_SetMode(channel, CH_MODE_OFF);
			dsg_state[channel] = DSG_STATE_REST_CHECK;
			dsg_rest_start_ms[channel] = sys_millis();
			dsg_hard_floor_hit[channel] = false;
			return true;
		}
	} else {
		dsg_below_cutoff_count[channel] = 0u;
	}

	return true;
}
