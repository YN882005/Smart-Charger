#ifndef ENCODER_H
#define ENCODER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
	ENCODER_EVENT_NONE = 0,
	ENCODER_EVENT_CW,
	ENCODER_EVENT_CCW,
	ENCODER_EVENT_PRESS,
	ENCODER_EVENT_DOUBLE_PRESS
} encoder_event_t;

#define EVENT_SINGLE_PRESS ENCODER_EVENT_PRESS
#define EVENT_DOUBLE_PRESS ENCODER_EVENT_DOUBLE_PRESS

void encoder_init(void);

/* Poll for button single press or double press */
encoder_event_t encoder_poll(void);

/* P01/P02/P07 - One unified logical action */
int8_t Encoder_GetAction(void);
int8_t Encoder_GetStep(bool is_value_picking); /* compatibility wrapper */
int8_t encoder_get_step(bool is_value_picking); /* compatibility wrapper */

/* Reset accumulator on screen changes */
void Encoder_ResetAccumulator(void);

/* Helper to simulate raw encoder detents */
void Encoder_SimulateDetent(int8_t detents);

#endif /* ENCODER_H */

/* P01 P02 P07 */
