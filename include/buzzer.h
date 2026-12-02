#ifndef BUZZER_H
#define BUZZER_H

#include <stdbool.h>
#include <stdint.h>
#include "config.h"

extern volatile uint16_t g_buzzer_phase_inc;

void buzzer_init(void);

/* P03/P04/P05 */
void Buzzer_PlayStartup(void);
void Buzzer_PlayModeStart(void);
void Buzzer_PlayBatteryInserted(void);
void Buzzer_PlayComplete(void);
void Buzzer_CancelMelody(void);
void Buzzer_PlayCompleteMelody(void); /* compatibility alias */

/* Convenience / compatibility functions */
void buzzer_beep(uint16_t duration_ms);
void buzzer_play_complete_melody(void);
bool buzzer_is_beeping(void);
void buzzer_tick_1ms_isr(void);
void buzzer_task(void);

#endif /* BUZZER_H */

/* P03 P04 P05 */
