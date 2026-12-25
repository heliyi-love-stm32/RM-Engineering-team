#ifndef TONE_SELECTOR_H
#define TONE_SELECTOR_H

#include "motor_DM.h"

extern DM_motor_t Tone_Selector_Motor;
uint8_t Tone_Selector_Start(uint8_t reverse, uint32_t now);
uint8_t Tone_Selector_Reached(uint32_t now);
uint8_t Tone_Selector_Timeout(uint32_t now);
can_status_t Tone_Selector_Send(void);

#endif
