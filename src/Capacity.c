#include "Capacity.h"

#include <stdint.h>

#include "config.h"
#include "Charging.h"
#include "Discharging.h"
#include "ina233.h"

/* Internal states for 2-stage sequence */
enum {
	CAP_SUBSTATE_NONE = 0,
	CAP_SUBSTATE_STAGE1_DSG,
	CAP_SUBSTATE_OCV_PAUSE,
	CAP_SUBSTATE_STAGE2_CHG,
	CAP_SUBSTATE_COMPLETE
};

static uint8_t  cap_substate[ACTIVE_CHANNELS];
static uint16_t cap_charge_current_ma[ACTIVE_CHANNELS];
static bool     cap_menu_enabled_flag[ACTIVE_CHANNELS];
static bool     cap_complete_flag[ACTIVE_CHANNELS];

static uint32_t cap_ma_ms[ACTIVE_CHANNELS];
static uint32_t cap_mas[ACTIVE_CHANNELS];
static uint32_t cap_mw_ms[ACTIVE_CHANNELS];
static uint32_t cap_mws[ACTIVE_CHANNELS];

static uint32_t cap_pause_start_ms[ACTIVE_CHANNELS];
static uint32_t cap_last_dsg_ms[ACTIVE_CHANNELS];
static uint32_t cap_stage2_start_ms[ACTIVE_CHANNELS];
static uint32_t cap_stage2_elapsed_ms_val[ACTIVE_CHANNELS];
static uint32_t cap_last_sample_ms[ACTIVE_CHANNELS];
static uint32_t cap_last_ein_poll_ms[ACTIVE_CHANNELS];

static ina233_energy_t cap_prev_ein[ACTIVE_CHANNELS];
static bool     cap_has_prev_ein[ACTIVE_CHANNELS];
static ina233_device_t *cap_device[ACTIVE_CHANNELS];

void capacity_init(void)
{
	uint8_t ch;
	for (ch = 0u; ch < ACTIVE_CHANNELS; ++ch) {
		cap_substate[ch] = CAP_SUBSTATE_NONE;
		cap_charge_current_ma[ch] = 0u;
		cap_menu_enabled_flag[ch] = false;
		cap_complete_flag[ch] = false;
		cap_ma_ms[ch] = 0u;
		cap_mas[ch] = 0u;
		cap_mw_ms[ch] = 0u;
		cap_mws[ch] = 0u;
		cap_pause_start_ms[ch] = 0u;
		cap_last_dsg_ms[ch] = 0u;
		cap_stage2_start_ms[ch] = 0u;
		cap_stage2_elapsed_ms_val[ch] = 0u;
		cap_last_sample_ms[ch] = 0u;
		cap_last_ein_poll_ms[ch] = 0u;
		cap_prev_ein[ch].raw_power_sum = 0u;
		cap_prev_ein[ch].sample_count = 0u;
		cap_has_prev_ein[ch] = false;
		cap_device[ch] = 0;
	}
}

void capacity_start(uint8_t channel, uint16_t charge_current_ma)
{
	if (channel >= ACTIVE_CHANNELS) {
		return;
	}

	cap_charge_current_ma[channel] = charge_current_ma;
	cap_substate[channel] = CAP_SUBSTATE_STAGE1_DSG;
	cap_complete_flag[channel] = false;
	cap_ma_ms[channel] = 0u;
	cap_mas[channel] = 0u;
	cap_mw_ms[channel] = 0u;
	cap_mws[channel] = 0u;
	cap_stage2_start_ms[channel] = 0u;
	cap_stage2_elapsed_ms_val[channel] = 0u;
	cap_last_sample_ms[channel] = 0u;
	cap_last_ein_poll_ms[channel] = 0u;
	cap_prev_ein[channel].raw_power_sum = 0u;
	cap_prev_ein[channel].sample_count = 0u;
	cap_has_prev_ein[channel] = false;

	/* Stage 1: Pre-Discharge to chemistry minimum cutoff */
	batt_chemistry_t chem;
	Channel_GetChemistry(channel, &chem);
	cap_last_dsg_ms[channel] = sys_millis();
	charging_stop(channel);
	/* Li-ion must be taken down to CAP_CUTOFF_LIION_MV (2.8 V) for a true capacity figure */
	uint16_t cutoff_mv = (chem.v_full_mv == CH1_FULL_CHARGE_MV)
		? CAP_CUTOFF_LIION_MV : chem.v_min_cutoff_mv;
	discharging_start(channel, cutoff_mv);
}

void capacity_stop(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return;
	}

	charging_stop(channel);
	discharging_stop(channel);
	cap_substate[channel] = CAP_SUBSTATE_NONE;
}

void capacity_task(void)
{
	/* Advanced via capacity_advance */
}

capacity_state_t capacity_get_state(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return CAP_STATE_IDLE;
	}
	if (cap_substate[channel] == CAP_SUBSTATE_STAGE1_DSG
		|| cap_substate[channel] == CAP_SUBSTATE_OCV_PAUSE) {
		return CAP_STATE_STAGE1_DISCHARGE;
	}
	if (cap_substate[channel] == CAP_SUBSTATE_STAGE2_CHG) {
		return CAP_STATE_STAGE2_CHARGE;
	}
	if (cap_substate[channel] == CAP_SUBSTATE_COMPLETE) {
		return CAP_STATE_DONE;
	}
	return CAP_STATE_IDLE;
}

bool capacity_is_active(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return false;
	}
	return cap_substate[channel] != CAP_SUBSTATE_NONE
		&& cap_substate[channel] != CAP_SUBSTATE_COMPLETE;
}

bool capacity_is_done(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return false;
	}
	return cap_substate[channel] == CAP_SUBSTATE_COMPLETE;
}

bool capacity_test_complete(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return false;
	}
	return cap_complete_flag[channel];
}

bool capacity_menu_enabled(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return false;
	}
	return cap_menu_enabled_flag[channel];
}

void capacity_menu_enable(uint8_t channel)
{
	if (channel < ACTIVE_CHANNELS) {
		cap_menu_enabled_flag[channel] = true;
	}
}

void capacity_menu_disable(uint8_t channel)
{
	if (channel < ACTIVE_CHANNELS) {
		cap_menu_enabled_flag[channel] = false;
	}
}

uint32_t capacity_measured_mah(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return 0u;
	}
	return cap_mas[channel] / 3600UL;
}

uint32_t capacity_measured_energy_mwh(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return 0u;
	}
	return cap_mws[channel] / 3600UL;
}

uint32_t capacity_get_stage2_elapsed_ms(uint8_t channel)
{
	if (channel >= ACTIVE_CHANNELS) {
		return 0u;
	}
	if (cap_substate[channel] == CAP_SUBSTATE_STAGE2_CHG && cap_stage2_start_ms[channel] > 0u) {
		return sys_millis() - cap_stage2_start_ms[channel];
	}
	return cap_stage2_elapsed_ms_val[channel];
}

void capacity_set_device(uint8_t channel, ina233_device_t *device)
{
	if (channel < ACTIVE_CHANNELS) {
		cap_device[channel] = device;
	}
}

static void capacity_poll_ein(uint8_t channel, const ina233_device_t *device, uint32_t now)
{
	if (device == 0) {
		return;
	}

	ina233_energy_t cur;
	if (!ina233_read_ein(device, &cur)) {
		return;
	}

	uint32_t dt_ms = now - cap_last_ein_poll_ms[channel];
	cap_last_ein_poll_ms[channel] = now;

	uint32_t d_acc;
	uint32_t d_samples;
	if (!cap_has_prev_ein[channel]) {
		d_acc = cur.raw_power_sum & 0x00FFFFFFUL;
		d_samples = cur.sample_count & 0x00FFFFFFUL;
		cap_has_prev_ein[channel] = true;
	} else {
		d_acc = (cur.raw_power_sum - cap_prev_ein[channel].raw_power_sum) & 0x00FFFFFFUL;
		d_samples = (cur.sample_count - cap_prev_ein[channel].sample_count) & 0x00FFFFFFUL;
	}
	cap_prev_ein[channel] = cur;

	if (d_samples > 0u && dt_ms > 0u) {
		uint32_t p_mw = (d_acc * INA233_POWER_MW_NUM) / (d_samples * INA233_POWER_MW_DEN);
		cap_mw_ms[channel] += p_mw * dt_ms;
		if (cap_mw_ms[channel] >= 1000UL) {
			uint32_t carry = cap_mw_ms[channel] / 1000UL;
			cap_mw_ms[channel] -= carry * 1000UL;
			cap_mws[channel] += carry;
		}
	}
}

void capacity_advance(uint8_t channel, uint16_t v_bat_mv, int16_t i_bat_ma,
	ina233_device_t *device)
{
	if (channel >= ACTIVE_CHANNELS) {
		return;
	}

	cap_device[channel] = device;
	uint32_t now = sys_millis();

	switch (cap_substate[channel]) {
	case CAP_SUBSTATE_STAGE1_DSG:
		if ((uint32_t)(now - cap_last_dsg_ms[channel]) >= DISCHARGE_PERIOD_MS) {
			cap_last_dsg_ms[channel] = now;
			discharging_control_step(channel, v_bat_mv);
		}
		if (discharging_is_done(channel)) {
			/* Stage 1 cutoff reached -> turn NMOS OFF and pause 2.0 s for OCV relaxation */
			discharging_stop(channel);
			cap_substate[channel] = CAP_SUBSTATE_OCV_PAUSE;
			cap_pause_start_ms[channel] = now;
		}
		break;

	case CAP_SUBSTATE_OCV_PAUSE:
		if (now - cap_pause_start_ms[channel] >= CAPACITY_OCV_PAUSE_MS) {
			/* OCV pause complete -> CLEAR_EIN (0xD6) & reset timer at Stage 2 start */
			if (device != 0) {
				ina233_reset_ein(device);
			}
			Channel_ResetCycleTimer(channel);
			cap_stage2_start_ms[channel] = now;
			cap_stage2_elapsed_ms_val[channel] = 0u;
			cap_last_sample_ms[channel] = now;
			cap_last_ein_poll_ms[channel] = now;
			cap_has_prev_ein[channel] = false;
			cap_ma_ms[channel] = 0u;
			cap_mas[channel] = 0u;
			cap_mw_ms[channel] = 0u;
			cap_mws[channel] = 0u;

			batt_chemistry_t chem;
			Channel_GetChemistry(channel, &chem);
			charging_start(channel, cap_charge_current_ma[channel], chem.v_full_mv);

			cap_substate[channel] = CAP_SUBSTATE_STAGE2_CHG;
		}
		break;

	case CAP_SUBSTATE_STAGE2_CHG: {
		charging_control_step(channel, v_bat_mv, i_bat_ma);

		/* 32-bit fixed-point Coulomb counting: ma_ms -> mAs -> mAh */
		uint32_t dt_ms = now - cap_last_sample_ms[channel];
		cap_last_sample_ms[channel] = now;
		if (i_bat_ma > 0 && dt_ms > 0u) {
			cap_ma_ms[channel] += (uint32_t)i_bat_ma * dt_ms;
			if (cap_ma_ms[channel] >= 1000UL) {
				uint32_t carry = cap_ma_ms[channel] / 1000UL;
				cap_ma_ms[channel] -= carry * 1000UL;
				cap_mas[channel] += carry;
			}
		}

		/* Poll READ_EIN <= 2 s (every 1000 ms) to avoid 24-bit rollover */
		if ((uint32_t)(now - cap_last_ein_poll_ms[channel]) >= CAPACITY_EIN_POLL_MS) {
			capacity_poll_ein(channel, device, now);
		}

		cap_stage2_elapsed_ms_val[channel] = now - cap_stage2_start_ms[channel];

		/* Full charge termination check */
		if (charging_is_done(channel)) {
			capacity_poll_ein(channel, device, now);
			charging_stop(channel);
			cap_substate[channel] = CAP_SUBSTATE_COMPLETE;
			cap_complete_flag[channel] = true;
		}
		break;
	}

	case CAP_SUBSTATE_COMPLETE:
	default:
		break;
	}
}
