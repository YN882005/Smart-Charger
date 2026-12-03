#include "Battery.h"

#include "Capacity.h"
#include "Charging.h"
#include "Discharging.h"
#include "ina233.h"
#include "config.h" /* sys_millis */

uint8_t soc_display[ACTIVE_CHANNELS];

static float s_ocv_filtered[TOTAL_CHANNELS];
static bool s_ocv_initialized[TOTAL_CHANNELS];
static uint8_t s_soc_start[TOTAL_CHANNELS];
static float s_chg_mah[TOTAL_CHANNELS];      /* charge delivered this session (mAh) */
static uint32_t s_last_ms[TOTAL_CHANNELS];   /* timestamp of last integration */
static bool s_chg_active[TOTAL_CHANNELS];    /* session started, start-SoC latched */
static mode_owner_t s_last_owner[TOTAL_CHANNELS]; /* last non-NONE owner (owner is NONE once DONE) */
static bool s_cv_active[TOTAL_CHANNELS];     /* CV taper tracking running */
static uint16_t s_cv_i0[TOTAL_CHANNELS];     /* peak current seen in CV (mA) */
static uint8_t s_cv_soc0[TOTAL_CHANNELS];    /* coulomb SoC at CV entry */
static uint8_t s_soc_prev[TOTAL_CHANNELS];   /* last SoC shown this session (monotonic) */
static bool s_done_full[TOTAL_CHANNELS];     /* DONE reached after a charge/capacity run -> show 100 */

static charging_state_t s_prev_charge_state[TOTAL_CHANNELS];

static uint8_t soc_from_ocv(uint8_t channel, float v_ocv_v)
{
	batt_chemistry_t chem;
	uint16_t v_mv;

	Channel_GetChemistry(channel, &chem);
	if (v_ocv_v >= 0.0f) {
		v_mv = (uint16_t)(v_ocv_v * 1000.0f);
	} else {
		v_mv = 0u;
	}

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

	/* P06 */
	return pgm_read_byte(&chem.soc_percent[count - 1u]);
}

void Battery_UpdateSoC(void)
{
	uint8_t ch;

	for (ch = 0u; ch < ACTIVE_CHANNELS; ++ch) {
		if (g_channels[ch].v_bat_mv < BATT_PRESENCE_THRESHOLD_MV
			|| g_channels[ch].top_state == STATE_FAULT
			|| g_channels[ch].top_state == STATE_DISCONNECTED) {
			soc_display[ch] = 0u; /* P06-FIX */
			s_chg_active[ch] = false; s_chg_mah[ch] = 0.0f;
			continue; /* P06-FIX */
		}

		batt_chemistry_t chem0;
		Channel_GetChemistry(ch, &chem0);
		uint16_t r_mohm = (chem0.v_full_mv == CH2_FULL_CHARGE_MV)
			? R_INT_MOHM_LIFEPO4 : R_INT_MOHM_LIION;

		if (g_channels[ch].owner != MODE_OWNER_NONE) {
			s_last_owner[ch] = g_channels[ch].owner;
		}
		if (g_channels[ch].top_state != STATE_DONE) {
			s_done_full[ch] = false;
		}
		float v_ocv = ((float)g_channels[ch].v_bat_mv * 0.001f)
			- (((float)g_channels[ch].i_bat_ma * (float)r_mohm) * 1e-6f);

		if (!s_ocv_initialized[ch]) {
			s_ocv_filtered[ch] = v_ocv;
			s_ocv_initialized[ch] = true;
		} else {
			s_ocv_filtered[ch] += (v_ocv - s_ocv_filtered[ch]) * 0.125f;
		}

		uint8_t soc_ocv = soc_from_ocv(ch, s_ocv_filtered[ch]);
		charging_state_t chg = charging_get_state(ch);

		if (g_channels[ch].owner == MODE_OWNER_NONE
			|| g_channels[ch].top_state == STATE_DONE
			|| g_channels[ch].owner == MODE_OWNER_STORAGE
			|| g_channels[ch].owner == MODE_OWNER_DISCHARGE
			|| g_channels[ch].owner == MODE_OWNER_CAPACITY) {
			if (g_channels[ch].top_state == STATE_DONE
				&& (s_last_owner[ch] == MODE_OWNER_CHARGE
					|| s_last_owner[ch] == MODE_OWNER_CAPACITY)) {
				s_done_full[ch] = true;
			}
			soc_display[ch] = (g_channels[ch].top_state == STATE_DONE && s_done_full[ch])
				? 100u : soc_ocv;
			s_chg_active[ch] = false; s_chg_mah[ch] = 0.0f;
			s_prev_charge_state[ch] = chg; /* P06-FIX */
			continue; /* P06-FIX */
		}

		if (g_channels[ch].owner == MODE_OWNER_CHARGE
			&& (chg == CHG_STATE_TRICKLE || chg == CHG_STATE_CC
				|| chg == CHG_STATE_CV || chg == CHG_STATE_LIMITED)) {
			uint32_t now = sys_millis();
			if (!s_chg_active[ch]) {
				/* latch start SoC ONCE per charge session (not on every state change) */
				s_chg_active[ch] = true;
				s_soc_start[ch] = (soc_ocv > 99u) ? 99u : soc_ocv;
				s_chg_mah[ch] = 0.0f;
				s_last_ms[ch] = now;
				s_cv_active[ch] = false;
				s_soc_prev[ch] = s_soc_start[ch];
			}

			/* integrate real elapsed time: mA * ms / 3.6e6 = mAh (independent of call rate) */
			uint32_t dt_ms = now - s_last_ms[ch];
			s_last_ms[ch] = now;
			if (g_channels[ch].i_bat_ma > 5) {
				s_chg_mah[ch] += ((float)g_channels[ch].i_bat_ma * (float)dt_ms) / 3600000.0f;
			}

			float mAh = s_chg_mah[ch];
			batt_chemistry_t chem;
			Channel_GetChemistry(ch, &chem);
			uint16_t cap_mah = (chem.v_full_mv == CH2_FULL_CHARGE_MV)
				? CAP_DEFAULT_MAH_LIFEPO4
				: CAP_DEFAULT_MAH_LIION; /* P06-FIX: resolve by existing chemistry */
			if (capacity_test_complete(ch) && capacity_measured_mah(ch) > 0) {
				cap_mah = (uint16_t)capacity_measured_mah(ch); /* P06-FIX: measured capacity wins */
			}

			float cap = (float)cap_mah; /* P06-FIX */
			/* delivered charge as % of capacity, added to start SoC */
			float soc_f = (float)s_soc_start[ch] + (mAh / cap) * 100.0f;
			uint8_t soc = (soc_f >= 99.0f) ? 99U : (uint8_t)soc_f;
			if (soc < s_soc_start[ch]) {
				soc = s_soc_start[ch];
			}

			/* CV phase: coulomb counting drifts with capacity error, so follow the current
			 * taper from the SoC at CV entry up to 99 % (100 % is shown at DONE). */
			if (chg == CHG_STATE_CV && g_channels[ch].i_bat_ma > 5) {
				uint16_t i_now = (uint16_t)g_channels[ch].i_bat_ma;
				if (!s_cv_active[ch]) {
					s_cv_active[ch] = true;
					s_cv_i0[ch] = i_now;
					s_cv_soc0[ch] = soc;
				} else if (i_now > s_cv_i0[ch]) {
					s_cv_i0[ch] = i_now;
				}
				float frac = 1.0f - ((float)i_now / (float)s_cv_i0[ch]);
				float soc_t = (float)s_cv_soc0[ch] + frac * (99.0f - (float)s_cv_soc0[ch]);
				if (soc_t > (float)soc) {
					soc = (soc_t >= 99.0f) ? 99U : (uint8_t)soc_t;
				}
			} else if (chg != CHG_STATE_CV) {
				s_cv_active[ch] = false;
			}

			/* never step backwards within one charge session */
			if (soc < s_soc_prev[ch]) {
				soc = s_soc_prev[ch];
			}
			s_soc_prev[ch] = soc;
			soc_display[ch] = soc; /* P06-FIX */
		}

		if (g_channels[ch].top_state == STATE_DONE) {
			soc_display[ch] = 100U; /* P06-FIX */
			s_chg_active[ch] = false; s_chg_mah[ch] = 0.0f;
		}
		s_prev_charge_state[ch] = chg;
	}
}
