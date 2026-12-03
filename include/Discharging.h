#ifndef DISCHARGING_H
#define DISCHARGING_H

#include <stdbool.h>
#include <stdint.h>
#include "config.h"

#define DSG_CUTOFF_MAX_ITEMS 12u

void discharging_init(void);
void discharging_start(uint8_t channel, uint16_t cutoff_voltage_mv);
void discharging_stop(uint8_t channel);
void discharging_task(void);
discharging_state_t discharging_get_state(uint8_t channel);
bool discharging_is_active(uint8_t channel);
bool discharging_is_done(uint8_t channel);
bool discharging_outputs_are_safe(void);
bool discharging_get_ui_ocv_mv(uint8_t channel, uint16_t *ocv_mv);
bool discharging_ui_probe_active(uint8_t channel);

/* Control step (50 ms). i_bat_ma is the measured current (negative when discharging);
 * it is used to compute the IR-compensated open-circuit estimate for cutoff detection. */
bool discharging_control_step(uint8_t channel, uint16_t v_bat_mv, int16_t i_bat_ma);

uint16_t discharging_get_cutoff_menu_item(uint8_t channel, uint8_t index);
uint8_t discharging_get_cutoff_menu_count(void);

#endif /* DISCHARGING_H */
