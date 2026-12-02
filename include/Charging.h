#ifndef CHARGING_H
#define CHARGING_H

#include <stdbool.h>
#include <stdint.h>
#include "config.h"

#if defined(DEBUG_CHG_LOG) || defined(DEBUG_OPENLOOP)
typedef struct {
	uint16_t i_set;
	uint16_t i_ref;
	uint16_t ocr_x16;
	uint16_t u_cc;
	uint16_t u_cv;
	uint8_t  sat;
	uint8_t  mode;
} charging_debug_t;
#endif

void charging_init(void);
void charging_start(uint8_t channel, uint16_t current_ma, uint16_t target_voltage_mv);
void charging_stop(uint8_t channel);
void charging_task(void);
void charging_set_current(uint8_t channel, uint16_t current_ma);
void charging_set_tick_dt_ok(bool dt_ok);
void charging_notify_twi_error(uint8_t channel);

charging_state_t charging_get_state(uint8_t channel);
bool charging_is_active(uint8_t channel);
bool charging_is_done(uint8_t channel);
bool charging_is_limited(uint8_t channel);
bool charging_outputs_are_safe(void);
uint8_t charging_get_pwm(uint8_t channel); /* P10-SAFETY: 8-bit equivalent 0..PWM_MAX_DUTY */
uint16_t charging_get_pwm_q4(uint8_t channel); /* Q8.4 equivalent 0..CHG_DUTY_Q12_MAX */
uint16_t charging_get_i_ref(uint8_t channel);
uint16_t charging_get_target_voltage(uint8_t channel); /* P10-SAFETY */

/* Control step: call every 20 ms from scheduler. Returns 8-bit equiv PWM (0..PWM_MAX_DUTY). */
uint8_t charging_control_step(uint8_t channel, uint16_t v_bat_mv, int16_t i_bat_ma);

#if defined(DEBUG_CHG_LOG) || defined(DEBUG_OPENLOOP)
void charging_get_debug(uint8_t channel, charging_debug_t *out);
#endif

#ifdef CHG_TESTING
void charging_test_limiter_init(uint8_t channel, uint16_t current_ma);
void charging_test_limiter_step(uint8_t channel, uint16_t now_ms,
	bool saturated_cc, int16_t i_bat_ma);
#endif

#endif /* CHARGING_H */
