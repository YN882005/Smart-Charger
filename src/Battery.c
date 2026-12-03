#include "Battery.h"

#include "Capacity.h"
#include "Charging.h"
#include "Discharging.h"
#include "ina233.h"
#include "Storage.h"
#include "config.h"

uint8_t soc_display[ACTIVE_CHANNELS];

static float s_ocv_filtered[TOTAL_CHANNELS];
static bool s_ocv_initialized[TOTAL_CHANNELS];

static uint8_t s_soc_start[TOTAL_CHANNELS];
static float s_chg_mah[TOTAL_CHANNELS];
static uint32_t s_last_chg_ms[TOTAL_CHANNELS];
static bool s_chg_active[TOTAL_CHANNELS];
static mode_owner_t s_last_owner[TOTAL_CHANNELS];
static bool s_cv_active[TOTAL_CHANNELS];
static uint16_t s_cv_i0[TOTAL_CHANNELS];
static float s_cv_soc0[TOTAL_CHANNELS];
static uint8_t s_soc_prev[TOTAL_CHANNELS];
static bool s_done_full[TOTAL_CHANNELS];

static uint8_t s_dsg_start[TOTAL_CHANNELS];
static float s_dsg_mah[TOTAL_CHANNELS];
static uint32_t s_last_dsg_ms[TOTAL_CHANNELS];
static bool s_dsg_active[TOTAL_CHANNELS];
static uint8_t s_dsg_soc_prev[TOTAL_CHANNELS];
static uint8_t s_dsg_display_prev[TOTAL_CHANNELS];

static uint16_t s_learned_cap_mah[TOTAL_CHANNELS];
static bool s_learned_cap_valid[TOTAL_CHANNELS];

#define CAP_MIN_PLAUSIBLE_MAH 10u
#define CAP_MAX_PLAUSIBLE_MAH 20000u

static uint8_t soc_from_ocv(uint8_t channel, float v_ocv_v)
{
	batt_chemistry_t chem;
	uint16_t v_mv;

	Channel_GetChemistry(channel, &chem);
	v_mv = (v_ocv_v > 0.0f) ? (uint16_t)(v_ocv_v * 1000.0f) : 0u;

	uint16_t count = chem.soc_lut_count;
	if (v_mv <= pgm_read_word(&chem.soc_voltage_mv[0])) {
		return pgm_read_byte(&chem.soc_percent[0]);
	}
	for (uint16_t i = 1u; i < count; ++i) {
		uint16_t v_hi = pgm_read_word(&chem.soc_voltage_mv[i]);
		if (v_mv <= v_hi) {
			uint16_t v_lo = pgm_read_word(&chem.soc_voltage_mv[i - 1u]);
			uint8_t p_lo = pgm_read_byte(&chem.soc_percent[i - 1u]);
			uint8_t p_hi = pgm_read_byte(&chem.soc_percent[i]);
			if (v_hi == v_lo) {
				return p_hi;
			}
			return (uint8_t)(p_lo + ((uint32_t)(v_mv - v_lo) * (p_hi - p_lo)) / (v_hi - v_lo));
		}
	}
	return pgm_read_byte(&chem.soc_percent[count - 1u]);
}

static float ocv_weight_from_current(int32_t i_abs_ma)
{
	if (i_abs_ma >= 500) {
		return 0.0f;
	}
	if (i_abs_ma <= 50) {
		return 1.0f;
	}
	return (float)(500 - i_abs_ma) / 450.0f;
}

static bool owner_is_charging(uint8_t ch)
{
	if (g_channels[ch].owner == MODE_OWNER_CHARGE) {
		return true;
	}
	return (g_channels[ch].owner == MODE_OWNER_CAPACITY
			&& capacity_get_state(ch) == CAP_STATE_STAGE2_CHARGE)
		|| (g_channels[ch].owner == MODE_OWNER_STORAGE
			&& storage_get_state(ch) == STG_STATE_SUB_CHARGE);
}

static bool owner_is_discharging(uint8_t ch)
{
	if (g_channels[ch].owner == MODE_OWNER_DISCHARGE) {
		return true;
	}
	return (g_channels[ch].owner == MODE_OWNER_CAPACITY
			&& capacity_get_state(ch) == CAP_STATE_STAGE1_DISCHARGE)
		|| (g_channels[ch].owner == MODE_OWNER_STORAGE
			&& storage_get_state(ch) == STG_STATE_SUB_DISCHARGE);
}

static uint16_t path_r_estimate_mohm(uint8_t ch)
{
	uint16_t r_meas = charging_get_r_path_mohm(ch);
	if (r_meas >= 50u && r_meas <= CHG_R_PATH_MAX_MOHM) {
		return r_meas;
	}
	batt_chemistry_t chem;
	Channel_GetChemistry(ch, &chem);
	uint16_t cell_ir = (chem.v_full_mv == CH2_FULL_CHARGE_MV)
		? R_INT_MOHM_LIFEPO4 : R_INT_MOHM_LIION;
	return (uint16_t)(cell_ir + 200u);
}

static int32_t i_abs_of(int16_t v)
{
	return (v < 0) ? -(int32_t)v : (int32_t)v;
}

static void reset_charge_session(uint8_t ch)
{
	s_chg_active[ch] = false;
	s_chg_mah[ch] = 0.0f;
	s_cv_active[ch] = false;
}

static void reset_discharge_session(uint8_t ch)
{
	s_dsg_active[ch] = false;
	s_dsg_mah[ch] = 0.0f;
	s_dsg_display_prev[ch] = 0u;
}

static void invalidate_capacity(uint8_t ch)
{
	s_learned_cap_valid[ch] = false;
	s_learned_cap_mah[ch] = 0u;
}

static bool capacity_lookup(uint8_t ch, uint16_t *out_mah)
{
	if (capacity_test_complete(ch)) {
		uint32_t measured = capacity_measured_mah(ch);
		if (measured >= CAP_MIN_PLAUSIBLE_MAH
			&& measured <= CAP_MAX_PLAUSIBLE_MAH) {
			*out_mah = (uint16_t)measured;
			return true;
		}
	}
	if (s_learned_cap_valid[ch]) {
		*out_mah = s_learned_cap_mah[ch];
		return true;
	}
	return false;
}

static void learn_capacity_from_span(uint8_t ch, float soc_span_pct, float delivered_mah)
{
	if (soc_span_pct < 50.0f || delivered_mah < (float)CAP_MIN_PLAUSIBLE_MAH) {
		return;
	}
	float learned = delivered_mah * 100.0f / soc_span_pct;
	if (learned >= (float)CAP_MIN_PLAUSIBLE_MAH
		&& learned <= (float)CAP_MAX_PLAUSIBLE_MAH) {
		s_learned_cap_mah[ch] = (uint16_t)learned;
		s_learned_cap_valid[ch] = true;
	}
}

/* Apply OCV snapshots only to the UI value; keep the internal estimator separate. */
static void set_soc_display(uint8_t ch, uint8_t soc_est, bool done_full)
{
	if (done_full) {
		soc_display[ch] = 100u;
		return;
	}

	uint8_t soc_final = soc_est;
	uint16_t ui_ocv_mv;

	if (owner_is_charging(ch)) {
		if (charging_get_ui_ocv_mv(ch, &ui_ocv_mv)) {
			soc_final = soc_from_ocv(ch, (float)ui_ocv_mv * 0.001f);
		}
		if (soc_final > 99u) {
			soc_final = 99u;
		}
		s_dsg_display_prev[ch] = soc_final;
	} else if (owner_is_discharging(ch)
		&& discharging_get_ui_ocv_mv(ch, &ui_ocv_mv)) {
		soc_final = soc_from_ocv(ch, (float)ui_ocv_mv * 0.001f);
		if (soc_final > s_dsg_display_prev[ch]) {
			soc_final = s_dsg_display_prev[ch];
		}
		s_dsg_display_prev[ch] = soc_final;
	} else if (owner_is_discharging(ch)
		&& soc_final > s_dsg_display_prev[ch]) {
		soc_final = s_dsg_display_prev[ch];
	} else if (owner_is_discharging(ch)) {
		s_dsg_display_prev[ch] = soc_final;
	}

	soc_display[ch] = soc_final;
}

void Battery_UpdateSoC(void)
{
	for (uint8_t ch = 0u; ch < ACTIVE_CHANNELS; ++ch) {
		if (g_channels[ch].v_bat_mv < BATT_PRESENCE_THRESHOLD_MV
			|| g_channels[ch].top_state == STATE_FAULT
			|| g_channels[ch].top_state == STATE_DISCONNECTED) {
			soc_display[ch] = 0u;
			reset_charge_session(ch);
			reset_discharge_session(ch);
			s_ocv_initialized[ch] = false;
			invalidate_capacity(ch);
			capacity_reset_measurement(ch);
			continue;
		}

		if (g_channels[ch].owner != MODE_OWNER_NONE) {
			s_last_owner[ch] = g_channels[ch].owner;
		}
		if (g_channels[ch].top_state != STATE_DONE) {
			s_done_full[ch] = false;
		}

		uint16_t r_mohm = path_r_estimate_mohm(ch);
		float v_ocv = ((float)g_channels[ch].v_bat_mv * 0.001f)
			- (((float)g_channels[ch].i_bat_ma * (float)r_mohm) * 1e-6f);

		if (!s_ocv_initialized[ch]) {
			s_ocv_filtered[ch] = v_ocv;
			s_ocv_initialized[ch] = true;
		} else {
			s_ocv_filtered[ch] += (v_ocv - s_ocv_filtered[ch]) * 0.125f;
		}

		charging_state_t chg = charging_get_state(ch);
		int32_t i_abs = i_abs_of(g_channels[ch].i_bat_ma);
		bool done = g_channels[ch].top_state == STATE_DONE;
		uint8_t soc_ocv = soc_from_ocv(ch, s_ocv_filtered[ch]);

		if (owner_is_discharging(ch)) {
			reset_charge_session(ch);
			uint32_t now = sys_millis();
			if (!s_dsg_active[ch]) {
				s_dsg_active[ch] = true;
				s_dsg_start[ch] = (soc_ocv > 99u) ? 99u : soc_ocv;
				s_dsg_mah[ch] = 0.0f;
				s_last_dsg_ms[ch] = now;
				s_dsg_soc_prev[ch] = s_dsg_start[ch];
				s_dsg_display_prev[ch] = s_dsg_start[ch];
			}

			uint32_t dt_ms = now - s_last_dsg_ms[ch];
			s_last_dsg_ms[ch] = now;
			if (g_channels[ch].i_bat_ma < -5) {
				s_dsg_mah[ch] += ((float)i_abs * (float)dt_ms) / 3600000.0f;
			}

			uint16_t cap_known;
			float soc_est;
			if (capacity_lookup(ch, &cap_known)) {
				float soc_coulomb = (float)s_dsg_start[ch]
					- (s_dsg_mah[ch] / (float)cap_known) * 100.0f;
				if (soc_coulomb < 0.0f) {
					soc_coulomb = 0.0f;
				}
				float weight = ocv_weight_from_current(i_abs);
				soc_est = weight * (float)soc_ocv
					+ (1.0f - weight) * soc_coulomb;
			} else {
				soc_est = (float)soc_ocv;
			}

			if (soc_est < 0.0f) {
				soc_est = 0.0f;
			}
			if (soc_est > 99.0f) {
				soc_est = 99.0f;
			}
			if (soc_est > (float)s_dsg_soc_prev[ch]) {
				soc_est = (float)s_dsg_soc_prev[ch];
			}
			s_dsg_soc_prev[ch] = (uint8_t)soc_est;
			set_soc_display(ch, (uint8_t)soc_est, false);
			continue;
		}

		if (owner_is_charging(ch)
			&& (chg == CHG_STATE_TRICKLE || chg == CHG_STATE_CC
				|| chg == CHG_STATE_CV || chg == CHG_STATE_LIMITED)) {
			reset_discharge_session(ch);
			uint32_t now = sys_millis();

			if (!s_chg_active[ch]) {
				if (i_abs > 100) {
					set_soc_display(ch, soc_ocv, false);
					continue;
				}
				s_chg_active[ch] = true;
				s_soc_start[ch] = (soc_ocv > 99u) ? 99u : soc_ocv;
				s_chg_mah[ch] = 0.0f;
				s_last_chg_ms[ch] = now;
				s_cv_active[ch] = false;
				s_soc_prev[ch] = s_soc_start[ch];
			}

			uint32_t dt_ms = now - s_last_chg_ms[ch];
			s_last_chg_ms[ch] = now;
			if (g_channels[ch].i_bat_ma > 5) {
				s_chg_mah[ch] += ((float)g_channels[ch].i_bat_ma * (float)dt_ms) / 3600000.0f;
			}

			uint16_t cap_known;
			float soc_est;
			if (capacity_lookup(ch, &cap_known)) {
				float soc_coulomb = (float)s_soc_start[ch]
					+ (s_chg_mah[ch] / (float)cap_known) * 100.0f;
				if (soc_coulomb > 99.0f) {
					soc_coulomb = 99.0f;
				}
				if (soc_coulomb < (float)s_soc_start[ch]) {
					soc_coulomb = (float)s_soc_start[ch];
				}
				float weight = ocv_weight_from_current(i_abs);
				soc_est = weight * (float)soc_ocv
					+ (1.0f - weight) * soc_coulomb;
			} else {
				soc_est = (float)soc_ocv;
			}

			if (chg == CHG_STATE_CV && g_channels[ch].i_bat_ma > 5) {
				uint16_t i_now = (uint16_t)g_channels[ch].i_bat_ma;
				if (!s_cv_active[ch]) {
					s_cv_active[ch] = true;
					s_cv_i0[ch] = i_now;
					s_cv_soc0[ch] = soc_est;
				} else if (i_now > s_cv_i0[ch]) {
					s_cv_i0[ch] = i_now;
				}
				if (s_cv_i0[ch] > 0u) {
					float frac = 1.0f - ((float)i_now / (float)s_cv_i0[ch]);
					float soc_taper = s_cv_soc0[ch]
						+ frac * (99.0f - s_cv_soc0[ch]);
					if (soc_taper > soc_est) {
						soc_est = soc_taper;
					}
				}
			} else if (chg != CHG_STATE_CV) {
				s_cv_active[ch] = false;
			}

			if (soc_est >= 99.0f) {
				soc_est = 99.0f;
			}
			if (soc_est < (float)s_soc_prev[ch]) {
				soc_est = (float)s_soc_prev[ch];
			}
			s_soc_prev[ch] = (uint8_t)soc_est;
			set_soc_display(ch, (uint8_t)soc_est, false);
			continue;
		}

		if (done && s_chg_active[ch]) {
			learn_capacity_from_span(ch,
				100.0f - (float)s_soc_start[ch],
				s_chg_mah[ch]);
		} else if (done && s_dsg_active[ch]) {
			learn_capacity_from_span(ch,
				(float)s_dsg_start[ch],
				s_dsg_mah[ch]);
		}

		reset_charge_session(ch);
		reset_discharge_session(ch);

		if (done && (s_last_owner[ch] == MODE_OWNER_CHARGE
				|| s_last_owner[ch] == MODE_OWNER_CAPACITY)) {
			s_done_full[ch] = true;
		}
		set_soc_display(ch, soc_ocv, done && s_done_full[ch]);
	}
}
