#include "Battery.h"

#include "Capacity.h"
#include "Charging.h"
#include "Discharging.h"
#include "ina233.h"

uint8_t soc_display[ACTIVE_CHANNELS];

static float s_ocv_filtered[TOTAL_CHANNELS];
static bool s_ocv_initialized[TOTAL_CHANNELS];
static uint8_t s_soc_start[TOTAL_CHANNELS];
static uint32_t charge_ticks[TOTAL_CHANNELS]; /* P06-FIX: raw 50 ms mA samples */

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
			charge_ticks[ch] = 0UL; /* P06-FIX: reset after disconnect or fault */
			continue; /* P06-FIX */
		}

		uint16_t r_mohm = (ch == 0u) ? R_INT_MOHM_LIION : R_INT_MOHM_LIFEPO4;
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
			|| g_channels[ch].owner == MODE_OWNER_DISCHARGE) {
			soc_display[ch] = soc_ocv; /* P06-FIX */
			charge_ticks[ch] = 0UL; /* P06-FIX: clean slate outside charge */
			s_prev_charge_state[ch] = chg; /* P06-FIX */
			continue; /* P06-FIX */
		}

		if (g_channels[ch].owner == MODE_OWNER_CHARGE
			&& (chg == CHG_STATE_TRICKLE || chg == CHG_STATE_CC
				|| chg == CHG_STATE_CV || chg == CHG_STATE_LIMITED)) {
			if (s_prev_charge_state[ch] != CHG_STATE_CC
				&& s_prev_charge_state[ch] != CHG_STATE_CV) {
				s_soc_start[ch] = soc_ocv;
				if (s_soc_start[ch] > 95u) {
					s_soc_start[ch] = 95u;
				}
			}

			if (g_channels[ch].i_bat_ma > 5) {
				charge_ticks[ch] += (uint32_t)g_channels[ch].i_bat_ma; /* P06-FIX/P08 */
			}

			float mAh = (float)charge_ticks[ch] / 72000.0f; /* P06-FIX */
			batt_chemistry_t chem;
			Channel_GetChemistry(ch, &chem);
			uint16_t cap_mah = (chem.v_full_mv == CH2_FULL_CHARGE_MV)
				? CAP_DEFAULT_MAH_LIFEPO4
				: CAP_DEFAULT_MAH_LIION; /* P06-FIX: resolve by existing chemistry */
			if (capacity_test_complete(ch) && capacity_measured_mah(ch) > 0) {
				cap_mah = (uint16_t)capacity_measured_mah(ch); /* P06-FIX: measured capacity wins */
			}

			float cap = (float)cap_mah; /* P06-FIX */
			uint8_t soc = s_soc_start[ch]
				+ (uint8_t)((mAh / cap) * (float)(99U - s_soc_start[ch])); /* P06-FIX */
			if (soc > 99U) {
				soc = 99U; /* P06-FIX */
			}
			if (soc < s_soc_start[ch]) {
				soc = s_soc_start[ch]; /* P06-FIX */
			}
			soc_display[ch] = soc; /* P06-FIX */
		}

		if (g_channels[ch].top_state == STATE_DONE) {
			soc_display[ch] = 100U; /* P06-FIX */
			charge_ticks[ch] = 0UL; /* P06-FIX: reset immediately on completion */
		}
		s_prev_charge_state[ch] = chg;
	}
}
