#ifndef DEBUG_LOG_H
#define DEBUG_LOG_H

#include <stdint.h>
#include "config.h"

#if defined(DEBUG_CHG_LOG) || defined(DEBUG_OPENLOOP)

void debug_log_init(void);
void debug_log_sample_adc_start(void);
uint16_t debug_log_read_vcc_mv(void);
void debug_log_charging_tick(uint8_t channel, uint32_t t_ms, int16_t i_meas_ma,
	uint16_t v_mv, uint16_t sample_age_ms, uint32_t tick_dt_us, uint16_t vcc_mv);

#else

static inline void debug_log_init(void) {}
static inline void debug_log_sample_adc_start(void) {}
static inline uint16_t debug_log_read_vcc_mv(void) { return 0u; }
static inline void debug_log_charging_tick(uint8_t channel, uint32_t t_ms,
	int16_t i_meas_ma, uint16_t v_mv, uint16_t sample_age_ms,
	uint32_t tick_dt_us, uint16_t vcc_mv)
{
	(void)channel;
	(void)t_ms;
	(void)i_meas_ma;
	(void)v_mv;
	(void)sample_age_ms;
	(void)tick_dt_us;
	(void)vcc_mv;
}

#endif /* DEBUG_CHG_LOG || DEBUG_OPENLOOP */

#endif /* DEBUG_LOG_H */
