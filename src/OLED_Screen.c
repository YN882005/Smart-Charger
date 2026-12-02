#include "OLED_Screen.h"

#include <avr/pgmspace.h>
#include <string.h>

#include "Buzzer.h"
#include "Charging.h"
#include "Discharging.h"
#include "Storage.h"
#include "Capacity.h"
#include "Battery.h"
#include "Encoder.h"
#include "config.h"
#include "twi.h"

/* No direct global active flag externs needed; uses Channel_* API */

#define SSD1306_WIDTH      128u
#define SSD1306_PAGE_COUNT 8u
#define OLED_CHUNK_BYTES   16u /* <= 0.6 ms per TWI chunk @ 388 kHz */
#define BATTERY_WIDTH      20u
#define DASH_VOLTAGE_AVG_SAMPLES 4u

/* -------------------------------------------------------------------------
 * PROGMEM 5x7 ASCII Font (subset covering 0-9, A-Z, punctuation)
 * ------------------------------------------------------------------------- */
static const uint8_t font5x7[][5] PROGMEM = {
	{0x00, 0x00, 0x00, 0x00, 0x00}, /* 0: space */
	{0x7E, 0x11, 0x11, 0x11, 0x7E}, /* 1: A */
	{0x7F, 0x49, 0x49, 0x49, 0x36}, /* 2: B */
	{0x3E, 0x41, 0x41, 0x41, 0x22}, /* 3: C */
	{0x7F, 0x41, 0x41, 0x22, 0x1C}, /* 4: D */
	{0x7F, 0x49, 0x49, 0x49, 0x41}, /* 5: E */
	{0x7F, 0x09, 0x09, 0x09, 0x01}, /* 6: F */
	{0x3E, 0x41, 0x49, 0x49, 0x7A}, /* 7: G */
	{0x7F, 0x08, 0x08, 0x08, 0x7F}, /* 8: H */
	{0x00, 0x41, 0x7F, 0x41, 0x00}, /* 9: I */
	{0x20, 0x40, 0x41, 0x3F, 0x01}, /* 10: J */
	{0x7F, 0x08, 0x14, 0x22, 0x41}, /* 11: K */
	{0x7F, 0x40, 0x40, 0x40, 0x40}, /* 12: L */
	{0x7F, 0x02, 0x0C, 0x02, 0x7F}, /* 13: M */
	{0x7F, 0x04, 0x08, 0x10, 0x7F}, /* 14: N */
	{0x3E, 0x41, 0x41, 0x41, 0x3E}, /* 15: O */
	{0x7F, 0x09, 0x09, 0x09, 0x06}, /* 16: P */
	{0x3E, 0x41, 0x51, 0x21, 0x5E}, /* 17: Q */
	{0x7F, 0x09, 0x19, 0x29, 0x46}, /* 18: R */
	{0x46, 0x49, 0x49, 0x49, 0x31}, /* 19: S */
	{0x01, 0x01, 0x7F, 0x01, 0x01}, /* 20: T */
	{0x3F, 0x40, 0x40, 0x40, 0x3F}, /* 21: U */
	{0x1F, 0x20, 0x40, 0x20, 0x1F}, /* 22: V */
	{0x3F, 0x40, 0x38, 0x40, 0x3F}, /* 23: W */
	{0x63, 0x14, 0x08, 0x14, 0x63}, /* 24: X */
	{0x07, 0x08, 0x70, 0x08, 0x07}, /* 25: Y */
	{0x61, 0x51, 0x49, 0x45, 0x43}, /* 26: Z */
	{0x3E, 0x51, 0x49, 0x45, 0x3E}, /* 27: 0 */
	{0x00, 0x42, 0x7F, 0x40, 0x00}, /* 28: 1 */
	{0x42, 0x61, 0x51, 0x49, 0x46}, /* 29: 2 */
	{0x21, 0x41, 0x45, 0x4B, 0x31}, /* 30: 3 */
	{0x18, 0x14, 0x12, 0x7F, 0x10}, /* 31: 4 */
	{0x27, 0x45, 0x45, 0x45, 0x39}, /* 32: 5 */
	{0x3C, 0x4A, 0x49, 0x49, 0x30}, /* 33: 6 */
	{0x01, 0x71, 0x09, 0x05, 0x03}, /* 34: 7 */
	{0x36, 0x49, 0x49, 0x49, 0x36}, /* 35: 8 */
	{0x06, 0x49, 0x49, 0x29, 0x1E}, /* 36: 9 */
	{0x00, 0x36, 0x36, 0x00, 0x00}, /* 37: : */
	{0x08, 0x08, 0x08, 0x08, 0x08}, /* 38: - */
	{0x00, 0x60, 0x60, 0x00, 0x00}, /* 39: . */
	{0x00, 0x41, 0x22, 0x14, 0x08}, /* 40: > */
	{0x00, 0x1C, 0x22, 0x41, 0x00}, /* 41: ( */
	{0x00, 0x41, 0x22, 0x1C, 0x00}, /* 42: ) */
	{0x00, 0x7F, 0x41, 0x41, 0x00}, /* 43: [ */
	{0x00, 0x41, 0x41, 0x7F, 0x00}, /* 44: ] */
	{0x00, 0x08, 0x3E, 0x08, 0x00}, /* 45: + */
	{0x23, 0x13, 0x08, 0x64, 0x62}, /* 46: % */
	{0x20, 0x10, 0x08, 0x04, 0x02}, /* 47: / */
	{0x14, 0x08, 0x3E, 0x08, 0x14}, /* 48: * */
	{0x00, 0x00, 0x5F, 0x00, 0x00}, /* 49: ! */
	{0x02, 0x01, 0x51, 0x09, 0x06}  /* 50: ? */
};

/* -------------------------------------------------------------------------
 * 20x40 Missing-Battery Bitmap in PROGMEM
 * ------------------------------------------------------------------------- */
/* X eyes are lowered and horizontally centered with the caret-shaped frown. */
static const uint8_t bmp_battery_dead[5][BATTERY_WIDTH] PROGMEM = {
	/* Page 1 (top cap) */
	{0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xE0,0xE0,0xE0,0xE0,0xE0,0xE0,0xE0,0x00,0x00,0x00,0x00,0x00,0x00},
	/* Page 2 (top rim and lowered X eyes) */
	{0xFF,0x01,0x01,0x89,0x51,0x21,0x51,0x89,0x01,0x01,0x01,0x01,0x89,0x51,0x21,0x51,0x89,0x01,0x01,0xFF},
	/* Page 3 (clear space between the eyes and mouth) */
	{0xFF,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFF},
	/* Page 4 (centered caret-shaped frown) */
	{0xFF,0x00,0x00,0x00,0x00,0x08,0x08,0x04,0x04,0x02,0x02,0x04,0x04,0x08,0x08,0x00,0x00,0x00,0x00,0xFF},
	/* Page 5 (bottom rim) */
	{0xFF,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0xFF}
};

static const uint8_t bmp_battery_segment_masks[5][5] PROGMEM = {
	/* Segment 1 (bottom), pages 1..5 */
	{0x00,0x00,0x00,0x00,0x3Eu},
	/* Segment 2 */
	{0x00,0x00,0x00,0xF8u,0x00},
	/* Segment 3 */
	{0x00,0x00,0xE0u,0x03u,0x00},
	/* Segment 4 */
	{0x00,0x80u,0x0Fu,0x00,0x00},
	/* Segment 5 (top) */
	{0x00,0x3Cu,0x00,0x00,0x00}
};

/* -------------------------------------------------------------------------
 * UI Screen State Machine
 * ------------------------------------------------------------------------- */
typedef enum {
	UI_SCREEN_MAIN = 0,          /* Menu 1: Default Main Split-Screen Dashboard */
	UI_SCREEN_CHANNEL,           /* Menu 2: Channel Select ([CH1] / [CH2]) */
	UI_SCREEN_FUNCTION,          /* Menu 3: Function Menu ([Charge], [Discharge], [Storage], [Capacity Test], [Stop]) */
	UI_SCREEN_SUB_CHARGE,        /* Sub-Menu 3A: Charge Current Limit */
	UI_SCREEN_SUB_DISCHARGE,     /* Sub-Menu 3B: Cutoff Voltage with wrap-around */
	UI_SCREEN_SUB_STORAGE,       /* Sub-Menu 3C: Storage Current Limit */
	UI_SCREEN_SUB_CAPACITY,      /* Sub-Menu 3D: Capacity Test Charge Current */
	UI_SCREEN_CAPACITY_RESULT    /* Menu 4: Conditional Capacity Analyzer Screen */
} ui_screen_t;

static ui_screen_t current_screen = UI_SCREEN_MAIN;
static uint8_t selected_channel = 0u;

static uint16_t selected_current_limit[INA233_CHANNEL_COUNT] = {
	CHG_CURRENT_DEFAULT_MA, CHG_CURRENT_DEFAULT_MA
};
static uint8_t selected_cutoff_index[INA233_CHANNEL_COUNT] = {0u, 0u};
static uint8_t g_function_index = 0u;

/* Animation timers */
static uint32_t g_anim_300ms_timer = 0u;
static bool     g_trickle_blink = false;

static uint32_t g_anim_350ms_timer = 0u;
static uint8_t  g_chg_flow_step = 0u;

static uint32_t g_anim_500ms_timer = 0u;
static bool     g_dsg_blink = false;

static uint8_t page_buffer[SSD1306_WIDTH];
static bool display_ready = false;

/* Non-blocking chunked flush state */
static bool        s_flush_active = false;
static uint8_t     s_flush_page = 0u;
static uint8_t     s_flush_col = 0u;
static ui_screen_t s_flush_screen = UI_SCREEN_MAIN;
static bool        s_dash_is_disc[2];
static uint16_t    s_dash_v_mv[2];
static int16_t     s_dash_i_ma[2];
static uint8_t     s_dash_soc[2];
static uint8_t     s_dash_segs[2];
static PGM_P       s_dash_badge[2];
static uint16_t    s_dash_voltage_history[INA233_CHANNEL_COUNT][DASH_VOLTAGE_AVG_SAMPLES];
static uint32_t    s_dash_voltage_sum[INA233_CHANNEL_COUNT];
static uint8_t     s_dash_voltage_count[INA233_CHANNEL_COUNT];
static uint8_t     s_dash_voltage_next[INA233_CHANNEL_COUNT];

static uint8_t glyph_index(char character)
{
	if (character >= 'a' && character <= 'z') {
		character = (char)(character - 'a' + 'A');
	}
	if (character == ' ') return 0u;
	if (character >= 'A' && character <= 'Z') return (uint8_t)(character - 'A' + 1);
	if (character >= '0' && character <= '9') return (uint8_t)(character - '0' + 27);
	if (character == ':') return 37u;
	if (character == '-') return 38u;
	if (character == '.') return 39u;
	if (character == '>') return 40u;
	if (character == '(') return 41u;
	if (character == ')') return 42u;
	if (character == '[') return 43u;
	if (character == ']') return 44u;
	if (character == '+') return 45u;
	if (character == '%') return 46u;
	if (character == '/') return 47u;
	if (character == '*') return 48u;
	if (character == '!') return 49u;
	if (character == '?') return 50u;
	return 0u;
}

static uint8_t draw_char_part(uint8_t col, char character, uint8_t vertical_offset, bool overflow)
{
	if ((uint16_t)col + 5u > SSD1306_WIDTH) {
		return col;
	}
	uint8_t glyph = glyph_index(character);
	for (uint8_t i = 0u; i < 5u; ++i) {
		uint8_t column = pgm_read_byte(&font5x7[glyph][i]);
		if (vertical_offset != 0u) {
			column = overflow
				? (uint8_t)(column >> (8u - vertical_offset))
				: (uint8_t)(column << vertical_offset);
		}
		page_buffer[col++] = column;
	}
	if (col < SSD1306_WIDTH) {
		page_buffer[col++] = 0x00u;
	}
	return col;
}

static uint8_t draw_text_part(uint8_t col, const char *str, uint8_t vertical_offset, bool overflow)
{
	while (*str != '\0' && (uint16_t)col + 5u <= SSD1306_WIDTH) {
		col = draw_char_part(col, *str++, vertical_offset, overflow);
	}
	return col;
}

static uint8_t draw_text_p_to_page(uint8_t col_start, PGM_P str_p)
{
	uint8_t col = col_start;
	char c;
	while ((c = (char)pgm_read_byte(str_p++)) != '\0' && (uint16_t)col + 5u <= SSD1306_WIDTH) {
		col = draw_char_part(col, c, 0u, false);
	}
	return col;
}

static uint8_t fmt_u32(char *buf, uint32_t val, uint8_t min_width, char pad)
{
	char rev[10];
	uint8_t n = 0u;
	uint8_t pos = 0u;

	if (val == 0u) {
		rev[n++] = '0';
	} else {
		while (val > 0u && n < (uint8_t)sizeof(rev)) {
			rev[n++] = (char)('0' + (uint8_t)(val % 10UL));
			val /= 10UL;
		}
	}

	/* P02 P04 P06 */

	while (n + pos < min_width) {
		buf[pos++] = pad;
	}
	while (n > 0u) {
		buf[pos++] = rev[--n];
	}
	buf[pos] = '\0';
	return pos;
}

static uint8_t draw_u32(uint8_t col, uint32_t val, uint8_t min_width, char pad)
{
	char num[11];
	fmt_u32(num, val, min_width, pad);
	return draw_text_part(col, num, 0u, false);
}

static uint8_t draw_mv_as_v(uint8_t col, uint16_t mv)
{
	col = draw_u32(col, (uint32_t)(mv / 1000u), 1u, '0');
	col = draw_char_part(col, '.', 0u, false);
	col = draw_u32(col, (uint32_t)((mv % 1000u) / 10u), 2u, '0');
	col = draw_char_part(col, 'V', 0u, false);
	return col;
}

static uint8_t draw_ma(uint8_t col, int16_t ma)
{
	uint16_t magnitude = (ma >= 0) ? (uint16_t)ma : (uint16_t)(-ma);
	col = draw_u32(col, (uint32_t)magnitude, 1u, ' ');
	col = draw_text_p_to_page(col, PSTR("mA"));
	return col;
}

static bool flush_page(uint8_t page)
{
	uint8_t cmd[3];
	cmd[0] = (uint8_t)(0xB0u | (page & 0x07u));
	cmd[1] = 0x00u; /* lower column start = 0 */
	cmd[2] = 0x10u; /* higher column start = 0 */

	if (!twi_write_packet(OLED_I2C_ADDRESS, 0x00u, cmd, 3u)) {
		return false;
	}
	return twi_write_packet(OLED_I2C_ADDRESS, 0x40u, page_buffer, SSD1306_WIDTH);
}

static bool flush_page_chunk(uint8_t page, uint8_t col, uint8_t len)
{
	uint8_t cmd[3];
	cmd[0] = (uint8_t)(0xB0u | (page & 0x07u));
	cmd[1] = (uint8_t)(0x00u | (col & 0x0Fu));
	cmd[2] = (uint8_t)(0x10u | ((col >> 4) & 0x0Fu));

	if (!twi_write_packet(OLED_I2C_ADDRESS, 0x00u, cmd, 3u)) {
		return false;
	}
	return twi_write_packet(OLED_I2C_ADDRESS, 0x40u, &page_buffer[col], len);
}

static uint8_t soc_to_segments(uint8_t soc)
{
	uint8_t seg = (uint8_t)((uint16_t)soc * 5u / 100u);
	if (seg > 4u) seg = 4u;
	return seg;
}

static uint8_t format_timer_str(char *buf, uint32_t ms)
{
	uint32_t total_s = ms / 1000UL;
	uint32_t hours   = total_s / 3600UL;
	uint32_t mins    = (total_s % 3600UL) / 60UL;
	uint32_t secs    = total_s % 60UL;
	uint8_t pos = 0u;

	if (hours > 0u) {
		pos += fmt_u32(&buf[pos], hours, 1u, '0');
		buf[pos++] = ':';
	}
	pos += fmt_u32(&buf[pos], mins, 2u, '0');
	buf[pos++] = ':';
	pos += fmt_u32(&buf[pos], secs, 2u, '0');
	return pos;
}

static void set_screen(ui_screen_t next)
{
	if (current_screen != next) {
		current_screen = next;
		s_flush_active = false;
		Encoder_ResetAccumulator();
	}
}

/* -------------------------------------------------------------------------
 * Battery Icon Rendering (20x40 pixels across pages 1..5)
 * ------------------------------------------------------------------------- */
static void render_battery_icon_page(uint8_t channel, uint8_t page, uint8_t col_start,
	bool is_disconnected, charging_state_t chg, discharging_state_t dsg, uint8_t seg_count)
{
	(void)channel;
	uint8_t p_idx = page - 1u; /* 0..4 */

	if (is_disconnected) {
		/* Render dead/missing broken battery bitmap */
		for (uint8_t c = 0u; c < BATTERY_WIDTH; ++c) {
			page_buffer[col_start + c] = pgm_read_byte(&bmp_battery_dead[p_idx][c]);
		}
		return;
	}

	/* Keep the battery silhouette aligned with the missing-battery icon. */
	for (uint8_t c = 0u; c < BATTERY_WIDTH; ++c) {
		uint8_t b = 0x00u;

		if (p_idx == 0u) {
			if (c >= 7u && c <= 13u) b |= 0xE0u;
		} else if (p_idx == 4u) {
			if (c == 0u || c == 19u) b |= 0xFFu;
			else b |= 0x80u;
		} else {
			if (c == 0u || c == 19u) b |= 0xFFu;
			else if (p_idx == 1u) b |= 0x01u;
		}

		for (uint8_t seg_num = 1u; seg_num <= 5u; ++seg_num) {
			bool fill_bar = false;

			if (chg == CHG_STATE_TRICKLE) {
				if (seg_num == 1u && g_trickle_blink) {
					fill_bar = true;
				}
			} else if (chg == CHG_STATE_CC || chg == CHG_STATE_CV || chg == CHG_STATE_LIMITED) {
				if (seg_num <= seg_count) {
					fill_bar = true;
				} else {
					uint8_t flow_bar = seg_count + 1u + g_chg_flow_step;
					if (flow_bar > 5u) flow_bar = seg_count + 1u;
					if (seg_num == flow_bar) {
						fill_bar = true;
					}
				}
			} else if (dsg == DSG_STATE_ACTIVE) {
				if (seg_num < seg_count) {
					fill_bar = true;
				} else if (seg_num == seg_count && g_dsg_blink) {
					fill_bar = true;
				}
			} else if (seg_num <= seg_count) {
				fill_bar = true;
			}

			if (fill_bar && c >= 2u && c <= 17u) {
				b |= pgm_read_byte(&bmp_battery_segment_masks[seg_num - 1u][p_idx]);
			}
		}

		page_buffer[col_start + c] = b;
	}
}

/* -------------------------------------------------------------------------
 * MENU 1: Split Screen Dashboard Rendering
 * ------------------------------------------------------------------------- */
static uint16_t dashboard_voltage_mv(uint8_t channel, bool discharge_mode,
	bool sample_valid, uint16_t sample_mv)
{
	if (!discharge_mode) {
		s_dash_voltage_sum[channel] = 0u;
		s_dash_voltage_count[channel] = 0u;
		s_dash_voltage_next[channel] = 0u;
		return sample_valid ? sample_mv : 0u;
	}

	if (sample_valid) {
		uint8_t next = s_dash_voltage_next[channel];
		if (s_dash_voltage_count[channel] == DASH_VOLTAGE_AVG_SAMPLES) {
			s_dash_voltage_sum[channel] -= s_dash_voltage_history[channel][next];
		} else {
			s_dash_voltage_count[channel]++;
		}
		s_dash_voltage_history[channel][next] = sample_mv;
		s_dash_voltage_sum[channel] += sample_mv;
		s_dash_voltage_next[channel] = (uint8_t)((next + 1u) % DASH_VOLTAGE_AVG_SAMPLES);
	}

	if (s_dash_voltage_count[channel] == 0u) {
		return sample_valid ? sample_mv : 0u;
	}
	return (uint16_t)((s_dash_voltage_sum[channel]
		+ (s_dash_voltage_count[channel] / 2u)) / s_dash_voltage_count[channel]);
}

static void prepare_dashboard_snapshot(const bool sample_valid[INA233_CHANNEL_COUNT],
	const ina233_raw_sample_t samples[INA233_CHANNEL_COUNT],
	const int16_t average_current_ma[INA233_CHANNEL_COUNT])
{
	uint32_t now = sys_millis();

	/* Animation state machine timers */
	if (now - g_anim_300ms_timer >= 300u) {
		g_anim_300ms_timer = now;
		g_trickle_blink = !g_trickle_blink;
	}
	if (now - g_anim_350ms_timer >= 350u) {
		g_anim_350ms_timer = now;
		g_chg_flow_step = (g_chg_flow_step + 1u) % 5u;
	}
	if (now - g_anim_500ms_timer >= 500u) {
		g_anim_500ms_timer = now;
		g_dsg_blink = !g_dsg_blink;
	}

	for (uint8_t ch = 0u; ch < 2u; ++ch) {
		charging_state_t cs = charging_get_state(ch);
		discharging_state_t ds = discharging_get_state(ch);
		storage_state_t ss = storage_get_state(ch);
		capacity_state_t ks = capacity_get_state(ch);

		bool active_power = charging_is_active(ch) || discharging_is_active(ch);
		bool discharge_mode = discharging_is_active(ch)
			|| ss == STG_STATE_SUB_DISCHARGE
			|| ks == CAP_STATE_STAGE1_DISCHARGE;
		uint16_t mv = dashboard_voltage_mv(ch, discharge_mode, sample_valid[ch],
			samples[ch].bus_voltage_mv);
		s_dash_v_mv[ch] = mv;
		s_dash_i_ma[ch] = sample_valid[ch] ? average_current_ma[ch] : 0;

		/* Keep fault presentation distinct from a disconnected battery. */
		if (g_channels[ch].top_state == STATE_FAULT) {
			s_dash_is_disc[ch] = false;
			s_dash_soc[ch] = soc_display[ch];
			s_dash_segs[ch] = soc_to_segments(s_dash_soc[ch]);
			switch (g_channels[ch].fault_code) {
			case FAULT_OVP: s_dash_badge[ch] = PSTR("OVP "); break;
			case FAULT_OCP: s_dash_badge[ch] = PSTR("OCP "); break;
			case FAULT_UVP: s_dash_badge[ch] = PSTR("UVP "); break;
			case FAULT_OPEN: s_dash_badge[ch] = PSTR("OPEN"); break;
			case FAULT_I2C: s_dash_badge[ch] = PSTR("I2C "); break;
			case FAULT_TIMEOUT: s_dash_badge[ch] = PSTR("TIME"); break;
			default: s_dash_badge[ch] = PSTR("FLT "); break;
			}
		} else if (!active_power && (g_channels[ch].top_state == STATE_DISCONNECTED || mv < BATT_PRESENCE_THRESHOLD_MV)) {
			s_dash_is_disc[ch] = true;
			s_dash_soc[ch] = 0u;
			s_dash_segs[ch] = 0u;
			s_dash_badge[ch] = (g_channels[ch].fault_code == FAULT_OPEN)
				? PSTR("OPEN") : PSTR("DISC");
		} else {
			s_dash_is_disc[ch] = false;
			s_dash_soc[ch] = soc_display[ch];
			s_dash_segs[ch] = soc_to_segments(s_dash_soc[ch]);

			if (g_channels[ch].top_state == STATE_DONE) {
				s_dash_badge[ch] = PSTR("DONE");
			} else if (ks == CAP_STATE_STAGE1_DISCHARGE || ks == CAP_STATE_STAGE2_CHARGE) {
				s_dash_badge[ch] = PSTR("CAP ");
			} else if (ss == STG_STATE_SUB_CHARGE || ss == STG_STATE_SUB_DISCHARGE || ss == STG_STATE_ASSESS) {
				s_dash_badge[ch] = PSTR("STR ");
			} else if (cs == CHG_STATE_TRICKLE) {
				s_dash_badge[ch] = PSTR("TRK ");
			} else if (cs == CHG_STATE_LIMITED) {
				s_dash_badge[ch] = PSTR("LIM ");
			} else if (cs == CHG_STATE_CC || cs == CHG_STATE_CV) {
				s_dash_badge[ch] = PSTR("CHG ");
			} else if (ds == DSG_STATE_ACTIVE || ds == DSG_STATE_REST_CHECK) {
				s_dash_badge[ch] = PSTR("DSG ");
			} else {
				s_dash_badge[ch] = PSTR("IDLE");
			}
		}
	}
}

static void render_dashboard_page(uint8_t page)
{
	memset(page_buffer, 0x00, SSD1306_WIDTH);

	/* Vertical dividing line between CH1 (cols 0..62) and CH2 (cols 64..127) */
	page_buffer[63] = 0xFFu;

	if (page == 0u) {
		/* Page 0: Headers and Mode Badges */
		uint8_t c1 = draw_text_p_to_page(2u, PSTR("CH1 "));
		draw_text_p_to_page(c1, s_dash_badge[0]);
		uint8_t c2 = draw_text_p_to_page(66u, PSTR("CH2 "));
		draw_text_p_to_page(c2, s_dash_badge[1]);
	} else if (page >= 1u && page <= 5u) {
		/* Pages 1..5: Animated Battery Icons (20x40 px) + Live Telemetry */
		render_battery_icon_page(0u, page, 4u, s_dash_is_disc[0],
			charging_get_state(0), discharging_get_state(0), s_dash_segs[0]);
		render_battery_icon_page(1u, page, 68u, s_dash_is_disc[1],
			charging_get_state(1), discharging_get_state(1), s_dash_segs[1]);

		/* Live Voltage/current and SoC text beside icons */
		if (page == 2u) {
			charging_state_t cs0 = charging_get_state(0u);
			charging_state_t cs1 = charging_get_state(1u);
			capacity_state_t ks0 = capacity_get_state(0u);
			capacity_state_t ks1 = capacity_get_state(1u);
			bool charging0 = cs0 == CHG_STATE_TRICKLE || cs0 == CHG_STATE_CC
				|| cs0 == CHG_STATE_CV || cs0 == CHG_STATE_LIMITED
				|| ks0 == CAP_STATE_STAGE2_CHARGE;
			bool charging1 = cs1 == CHG_STATE_TRICKLE || cs1 == CHG_STATE_CC
				|| cs1 == CHG_STATE_CV || cs1 == CHG_STATE_LIMITED
				|| ks1 == CAP_STATE_STAGE2_CHARGE;

			if (!s_dash_is_disc[0]) {
				if (charging0) draw_ma(26u, s_dash_i_ma[0]);
				else draw_mv_as_v(26u, s_dash_v_mv[0]);
			} else {
				draw_text_p_to_page(26u, PSTR("--.--V"));
			}
			if (!s_dash_is_disc[1]) {
				if (charging1) draw_ma(90u, s_dash_i_ma[1]);
				else draw_mv_as_v(90u, s_dash_v_mv[1]);
			} else {
				draw_text_p_to_page(90u, PSTR("--.--V"));
			}
		} else if (page == 4u) {
			if (!s_dash_is_disc[0]) {
				uint8_t c = draw_u32(26u, s_dash_soc[0], 3u, ' ');
				draw_char_part(c, '%', 0u, false);
			} else {
				draw_text_p_to_page(26u, PSTR("NO BAT"));
			}
			if (!s_dash_is_disc[1]) {
				uint8_t c = draw_u32(90u, s_dash_soc[1], 3u, ' ');
				draw_char_part(c, '%', 0u, false);
			} else {
				draw_text_p_to_page(90u, PSTR("NO BAT"));
			}
		}
	} else if (page == 6u || page == 7u) {
#ifdef CHG_DIAG_DISPLAY
		for (uint8_t ch = 0u; ch < 2u; ++ch) {
			char line[12];
			uint8_t pos = 0u;
			uint8_t col = (ch == 0u) ? 1u : 65u;

			if (page == 6u) {
				line[pos++] = 'S';
				pos = (uint8_t)(pos + fmt_u32(&line[pos], selected_current_limit[ch], 4u, ' '));
				line[pos++] = 'R';
				pos = (uint8_t)(pos + fmt_u32(&line[pos], charging_get_i_ref(ch), 4u, ' '));
			} else {
				pos = (uint8_t)(pos + fmt_u32(&line[pos], g_channels[ch].v_bat_mv, 4u, '0'));
				line[pos++] = 'P';
				pos = (uint8_t)(pos + fmt_u32(&line[pos], charging_get_pwm(ch), 3u, ' '));
				switch (charging_get_state(ch)) {
				case CHG_STATE_CC:      line[pos++] = 'C'; line[pos++] = 'C'; break;
				case CHG_STATE_CV:      line[pos++] = 'C'; line[pos++] = 'V'; break;
				case CHG_STATE_LIMITED: line[pos++] = 'L'; line[pos++] = 'M'; break;
				case CHG_STATE_TRICKLE: line[pos++] = 'T'; line[pos++] = 'R'; break;
				case CHG_STATE_DONE:    line[pos++] = 'D'; line[pos++] = 'N'; break;
				case CHG_STATE_FAULT:   line[pos++] = 'F'; line[pos++] = 'L'; break;
				default:                line[pos++] = 'I'; line[pos++] = 'D'; break;
				}
			}
			line[pos] = '\0';
			draw_text_part(col, line, 0u, false);
		}
#else
		/* Pages 6..7: Cycle Timers shifted three pixels below page 6's start */
		char t1[12], t2[12];
		uint8_t t1_len = format_timer_str(t1, Channel_GetCycleElapsedMs(0u));
		uint8_t t2_len = format_timer_str(t2, Channel_GetCycleElapsedMs(1u));
		uint8_t t1_col = (uint8_t)((64u - (uint8_t)(t1_len * 6u)) / 2u);
		uint8_t t2_col = (uint8_t)(64u + (64u - (uint8_t)(t2_len * 6u)) / 2u);
		bool overflow = (page == 7u);
		draw_text_part(t1_col, t1, 3u, overflow);
		draw_text_part(t2_col, t2, 3u, overflow);
#endif
	}
}

/* -------------------------------------------------------------------------
 * Menu Screens Rendering
 * ------------------------------------------------------------------------- */
static void render_menu_page(ui_screen_t scr, uint8_t page)
{
	uint8_t page_offset = (scr == UI_SCREEN_CAPACITY_RESULT) ? 0u : 1u;
	uint8_t content_page = page;
	if (page_offset != 0u) {
		content_page = (page == 0u) ? UINT8_MAX : (uint8_t)(page - page_offset);
	}
	memset(page_buffer, 0x00, SSD1306_WIDTH);

	switch (scr) {
	case UI_SCREEN_CHANNEL:
		if (content_page == 0u) {
			draw_text_p_to_page(16u, PSTR("[SELECT CHANNEL]"));
		} else if (content_page == 2u) {
			draw_text_p_to_page(8u, (selected_channel == 0u)
				? PSTR("> [CH1] LI-ION") : PSTR("  [CH1] LI-ION"));
		} else if (content_page == 4u) {
			draw_text_p_to_page(8u, (selected_channel == 1u)
				? PSTR("> [CH2] LIFEPO4") : PSTR("  [CH2] LIFEPO4"));
		}
		break;

	case UI_SCREEN_FUNCTION:
		if (content_page == 0u) {
			uint8_t c = draw_text_p_to_page(4u, PSTR("CH"));
			c = draw_u32(c, (uint32_t)(selected_channel + 1u), 1u, '0');
			draw_text_p_to_page(c, PSTR(" FUNCTION MENU"));
		} else if (content_page >= 1u && content_page <= 5u) {
			static const char f0[] PROGMEM = "[Charge]";
			static const char f1[] PROGMEM = "[Discharge]";
			static const char f2[] PROGMEM = "[Storage]";
			static const char f3[] PROGMEM = "[Capacity Test]";
			static const char f4[] PROGMEM = "[Stop / Idle]";
			static const char *const f_names[] PROGMEM = { f0, f1, f2, f3, f4 };
			uint8_t f_idx = content_page - 1u;
			draw_text_p_to_page(6u, (g_function_index == f_idx) ? PSTR("> ") : PSTR("  "));
			draw_text_p_to_page(18u, (PGM_P)pgm_read_word(&f_names[f_idx]));
		}
		break;

	case UI_SCREEN_SUB_CHARGE:
		if (content_page == 0u) {
			uint8_t c = draw_text_p_to_page(4u, PSTR("CH"));
			c = draw_u32(c, (uint32_t)(selected_channel + 1u), 1u, '0');
			draw_text_p_to_page(c, PSTR(" CHARGE CURRENT"));
		} else if (content_page == 2u) {
			uint8_t c = draw_text_p_to_page(10u, PSTR("CURRENT: "));
			c = draw_u32(c, selected_current_limit[selected_channel], 1u, '0');
			draw_text_p_to_page(c, PSTR(" mA"));
		} else if (content_page == 6u) {
			draw_text_p_to_page(8u, PSTR("(100 .. 1200 mA)"));
		}
		break;

	case UI_SCREEN_SUB_DISCHARGE:
		if (content_page == 0u) {
			uint8_t c = draw_text_p_to_page(10u, PSTR("CH"));
			c = draw_u32(c, (uint32_t)(selected_channel + 1u), 1u, '0');
			draw_text_p_to_page(c, PSTR(" DSG CUTOFF"));
		} else if (content_page == 2u) {
			uint16_t cut = discharging_get_cutoff_menu_item(selected_channel,
				selected_cutoff_index[selected_channel]);
			uint8_t c = draw_text_p_to_page(6u, PSTR("TARGET: "));
			if (selected_cutoff_index[selected_channel] == 0u) {
				c = draw_text_p_to_page(c, PSTR("MAX ("));
				c = draw_mv_as_v(c, cut);
				draw_char_part(c, ')', 0u, false);
			} else {
				draw_mv_as_v(c, cut);
			}
		}
		break;

	case UI_SCREEN_SUB_STORAGE:
		if (content_page == 0u) {
			uint8_t c = draw_text_p_to_page(10u, PSTR("CH"));
			c = draw_u32(c, (uint32_t)(selected_channel + 1u), 1u, '0');
			draw_text_p_to_page(c, PSTR(" STORAGE MODE"));
		} else if (content_page == 2u) {
			batt_chemistry_t chem;
			Channel_GetChemistry(selected_channel, &chem);
			uint8_t c = draw_text_p_to_page(12u, PSTR("TARGET: "));
			draw_mv_as_v(c, chem.v_storage_mv);
		} else if (content_page == 4u) {
			uint8_t c = draw_text_p_to_page(8u, PSTR("CHG LIMIT: "));
			c = draw_u32(c, selected_current_limit[selected_channel], 1u, '0');
			draw_text_p_to_page(c, PSTR(" mA"));
		}
		break;

	case UI_SCREEN_SUB_CAPACITY:
		if (content_page == 0u) {
			uint8_t c = draw_text_p_to_page(4u, PSTR("CH"));
			c = draw_u32(c, (uint32_t)(selected_channel + 1u), 1u, '0');
			draw_text_p_to_page(c, PSTR(" CAPACITY TEST"));
		} else if (content_page == 2u) {
			draw_text_p_to_page(8u, PSTR("STAGE 1: PRE-DSG"));
		} else if (content_page == 3u) {
			uint8_t c = draw_text_p_to_page(8u, PSTR("STAGE 2: CHG "));
			c = draw_u32(c, selected_current_limit[selected_channel], 1u, '0');
			draw_text_p_to_page(c, PSTR(" mA"));
		}
		break;

	case UI_SCREEN_CAPACITY_RESULT:
		if (content_page == 0u) {
			uint8_t c = draw_text_p_to_page(4u, PSTR("CH"));
			c = draw_u32(c, (uint32_t)(selected_channel + 1u), 1u, '0');
			draw_text_p_to_page(c, PSTR(" CAPACITY RESULT"));
		} else if (content_page == 2u) {
			capacity_state_t cs = capacity_get_state(selected_channel);
			PGM_P st_str = PSTR("COMPLETE");
			if (cs == CAP_STATE_STAGE1_DISCHARGE) st_str = PSTR("STAGE 1 DSG");
			else if (cs == CAP_STATE_STAGE2_CHARGE) st_str = PSTR("STAGE 2 CHG");
			uint8_t c = draw_text_p_to_page(6u, PSTR("STAGE: "));
			draw_text_p_to_page(c, st_str);
		} else if (content_page == 3u) {
			char tbuf[12];
			format_timer_str(tbuf, capacity_get_stage2_elapsed_ms(selected_channel));
			uint8_t c = draw_text_p_to_page(6u, PSTR("TIME:  "));
			draw_text_part(c, tbuf, 0u, false);
		} else if (content_page == 4u) {
			uint32_t mwh = capacity_measured_energy_mwh(selected_channel);
			uint8_t c = draw_text_p_to_page(6u, PSTR("ENERGY: "));
			c = draw_u32(c, mwh / 1000UL, 1u, '0');
			c = draw_char_part(c, '.', 0u, false);
			c = draw_u32(c, (mwh % 1000UL) / 10UL, 2u, '0');
			draw_text_p_to_page(c, PSTR(" Wh"));
		} else if (content_page == 5u) {
			uint32_t mah = capacity_measured_mah(selected_channel);
			uint8_t c = draw_text_p_to_page(6u, PSTR("CAP:    "));
			c = draw_u32(c, mah, 1u, '0');
			draw_text_p_to_page(c, PSTR(" mAh"));
		} else if (content_page == 7u) {
			draw_text_p_to_page(36u, PSTR("[ PRESS OK ]"));
		}
		break;

	default:
		break;
	}
}

/* -------------------------------------------------------------------------
 * Public Driver API
 * ------------------------------------------------------------------------- */
bool oled_screen_clear(void)
{
	memset(page_buffer, 0x00, SSD1306_WIDTH);
	for (uint8_t page = 0u; page < SSD1306_PAGE_COUNT; ++page) {
		if (!flush_page(page)) {
			return false;
		}
	}
	return true;
}

bool oled_screen_init(void)
{
	static const uint8_t init_cmds[] PROGMEM = {
		0xAEu,       /* Display OFF */
		0xD5u, 0x80u,/* Set display clock divide ratio/oscillator freq */
		0xA8u, 0x3Fu,/* Set multiplex ratio (64) */
		0xD3u, 0x00u,/* Set display offset */
		0x40u,       /* Set start line address */
		0x8Du, 0x14u,/* Enable charge pump */
		0x20u, 0x02u,/* Page addressing mode */
		0xA1u,       /* Set segment re-map (col 127 mapped to SEG0) */
		0xC8u,       /* Set COM output scan direction (remapped) */
		0xDAu, 0x12u,/* Set COM pins hardware config */
		0x81u, 0xCFu,/* Set contrast control */
		0xD9u, 0xF1u,/* Set pre-charge period */
		0xDBu, 0x40u,/* Set VCOMH deselect level */
		0xA4u,       /* Entire display ON from RAM */
		0xA6u,       /* Normal display (non-inverted) */
		0xAFu        /* Display ON */
	};

	if (!twi_write_packet_p(OLED_I2C_ADDRESS, 0x00u, (PGM_P)init_cmds, sizeof(init_cmds))) {
		display_ready = false;
		return false;
	}

	current_screen = UI_SCREEN_MAIN;
	selected_channel = 0u;
	g_function_index = 0u;
	selected_current_limit[0] = CHG_CURRENT_DEFAULT_MA;
	selected_current_limit[1] = CHG_CURRENT_DEFAULT_MA;
	selected_cutoff_index[0] = 0u;
	selected_cutoff_index[1] = 0u;

	display_ready = oled_screen_clear();
	return display_ready;
}

bool oled_screen_task(void)
{
	if (!display_ready || !s_flush_active) {
		return false;
	}

	if (s_flush_col == 0u) {
		if (s_flush_screen == UI_SCREEN_MAIN) {
			render_dashboard_page(s_flush_page);
		} else {
			render_menu_page(s_flush_screen, s_flush_page);
		}
	}

	if (!flush_page_chunk(s_flush_page, s_flush_col, OLED_CHUNK_BYTES)) {
		s_flush_active = false;
		return false;
	}

	s_flush_col = (uint8_t)(s_flush_col + OLED_CHUNK_BYTES);
	if (s_flush_col >= SSD1306_WIDTH) {
		s_flush_col = 0u;
		s_flush_page++;
		if (s_flush_page >= SSD1306_PAGE_COUNT) {
			s_flush_active = false;
			return false;
		}
	}
	return true;
}

bool oled_screen_render(const bool sample_valid[INA233_CHANNEL_COUNT],
	const ina233_raw_sample_t samples[INA233_CHANNEL_COUNT],
	const int16_t average_current_ma[INA233_CHANNEL_COUNT], bool alert_active)
{
	(void)alert_active;
	if (!display_ready) {
		return false;
	}

	if (s_flush_active) {
		return oled_screen_task();
	}

	s_flush_screen = current_screen;
	if (s_flush_screen == UI_SCREEN_MAIN) {
		prepare_dashboard_snapshot(sample_valid, samples, average_current_ma);
	}
	s_flush_page = 0u;
	s_flush_col = 0u;
	s_flush_active = true;
	(void)oled_screen_task();
	return true;
}

/* -------------------------------------------------------------------------
 * Encoder Event Router
 * ------------------------------------------------------------------------- */
void oled_screen_handle_encoder_event(encoder_event_t event)
{
	/* GLOBAL SHORTCUT: double-press from ANY screen returns to Menu 1 */
	if (event == ENCODER_EVENT_DOUBLE_PRESS) {
		set_screen(UI_SCREEN_MAIN);
		return;
	}

	/* P01/P02/P07 - one unified encoder action */
	int8_t step = Encoder_GetAction();

	if (step != 0) {
		if (current_screen == UI_SCREEN_MAIN) {
			/* From Menu 1, rotate into Menu 4 if capacity screen enabled on any channel, else Menu 2 */
			uint8_t cap_ch = selected_channel;
			if (!capacity_menu_enabled(cap_ch)) {
				for (uint8_t ch = 0u; ch < ACTIVE_CHANNELS; ++ch) {
					if (capacity_menu_enabled(ch)) {
						cap_ch = ch;
						break;
					}
				}
			}
			if (capacity_menu_enabled(cap_ch)) {
				selected_channel = cap_ch;
				set_screen(UI_SCREEN_CAPACITY_RESULT);
			} else {
				set_screen(UI_SCREEN_CHANNEL);
			}
		} else if (current_screen == UI_SCREEN_CHANNEL) {
			if (step > 0) {
				selected_channel = (selected_channel + 1u) % ACTIVE_CHANNELS;
			} else {
				selected_channel = (selected_channel + ACTIVE_CHANNELS - 1u) % ACTIVE_CHANNELS;
			}
		} else if (current_screen == UI_SCREEN_FUNCTION) {
			if (step > 0) {
				g_function_index = (g_function_index + 1u) % 5u;
			} else {
				g_function_index = (g_function_index + 4u) % 5u;
			}
		} else if (current_screen == UI_SCREEN_SUB_CHARGE
			|| current_screen == UI_SCREEN_SUB_STORAGE
			|| current_screen == UI_SCREEN_SUB_CAPACITY) {
			/* P02 - same action size for every value */
			if (step > 0 && selected_current_limit[selected_channel] < CHG_CURRENT_MAX_MA) {
				selected_current_limit[selected_channel] += CHG_CURRENT_STEP_MA;
			} else if (step < 0 && selected_current_limit[selected_channel] > CHG_CURRENT_MIN_MA) {
				selected_current_limit[selected_channel] -= CHG_CURRENT_STEP_MA;
			}
		} else if (current_screen == UI_SCREEN_SUB_DISCHARGE) {
			/* P02 - retain circular wrap-around */
			uint8_t count = discharging_get_cutoff_menu_count();
			if (step > 0) {
				selected_cutoff_index[selected_channel] =
					(selected_cutoff_index[selected_channel] + 1u) % count;
			} else {
				selected_cutoff_index[selected_channel] =
					(selected_cutoff_index[selected_channel] + count - 1u) % count;
			}
		} else if (current_screen == UI_SCREEN_CAPACITY_RESULT) {
			/* Cycle back to main */
			set_screen(UI_SCREEN_MAIN);
		}
	}

	/* -------------------------------------------------------------
	 * 2. PUSH-BUTTON (PRESS) HANDLING
	 * ------------------------------------------------------------- */
	if (event != EVENT_SINGLE_PRESS) {
		return;
	}

	switch (current_screen) {
	case UI_SCREEN_MAIN:
		set_screen(UI_SCREEN_CHANNEL);
		break;

	case UI_SCREEN_CHANNEL:
		set_screen(UI_SCREEN_FUNCTION);
		break;

	case UI_SCREEN_FUNCTION:
		switch (g_function_index) {
		case 0u: set_screen(UI_SCREEN_SUB_CHARGE); break;
		case 1u: set_screen(UI_SCREEN_SUB_DISCHARGE); break;
		case 2u: set_screen(UI_SCREEN_SUB_STORAGE); break;
		case 3u: set_screen(UI_SCREEN_SUB_CAPACITY); break;
		case 4u: /* Stop / Idle */
			Channel_StopMode(selected_channel);
			set_screen(UI_SCREEN_MAIN);
			break;
		default:
			break;
		}
		break;

	case UI_SCREEN_SUB_CHARGE:
		Channel_StartMode(selected_channel, MODE_OWNER_CHARGE,
			selected_current_limit[selected_channel], 0u);
		Buzzer_PlayModeStart();
		set_screen(UI_SCREEN_MAIN);
		break;

	case UI_SCREEN_SUB_DISCHARGE: {
		uint16_t cutoff = discharging_get_cutoff_menu_item(selected_channel,
			selected_cutoff_index[selected_channel]);
		Channel_StartMode(selected_channel, MODE_OWNER_DISCHARGE, 0u, cutoff);
		Buzzer_PlayModeStart();
		set_screen(UI_SCREEN_MAIN);
		break;
	}

	case UI_SCREEN_SUB_STORAGE:
		Channel_StartMode(selected_channel, MODE_OWNER_STORAGE,
			selected_current_limit[selected_channel], 0u);
		Buzzer_PlayModeStart();
		set_screen(UI_SCREEN_MAIN);
		break;

	case UI_SCREEN_SUB_CAPACITY:
		Channel_StartMode(selected_channel, MODE_OWNER_CAPACITY,
			selected_current_limit[selected_channel], 0u);
		Buzzer_PlayModeStart();
		set_screen(UI_SCREEN_MAIN);
		break;

	case UI_SCREEN_CAPACITY_RESULT:
		/* Once capacity test is complete and user presses OK -> dismiss Menu 4 */
		if (capacity_test_complete(selected_channel)) {
			capacity_menu_disable(selected_channel);
		}
		set_screen(UI_SCREEN_MAIN);
		break;

	default:
		set_screen(UI_SCREEN_MAIN);
		break;
	}
}
