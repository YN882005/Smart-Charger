#ifndef BATTERY_H
#define BATTERY_H

#include <stdint.h>
#include "config.h"

extern uint8_t soc_display[ACTIVE_CHANNELS];

void Battery_UpdateSoC(void);

#endif /* BATTERY_H */

/* P06 */
