#ifndef TONE_SELECTOR_H
#define TONE_SELECTOR_H

#include "motor_DM.h"

extern DM_motor_t Tone_Selector_Motor;
uint8_t Tone_Selector_RegisterReply(const can_msg_t *slot, const uint8_t *data, uint8_t len);
uint8_t Tone_Selector_Poll(uint32_t now, uint8_t poll);
uint8_t Tone_Selector_PositionOK(void);
uint8_t Tone_Selector_Fresh(uint32_t now);
uint8_t Tone_Selector_Start(uint8_t reverse, uint32_t now);
uint8_t Tone_Selector_Reached(uint32_t now);
uint8_t Tone_Selector_Timeout(uint32_t now);
uint8_t Tone_Selector_CanReverse(uint32_t now, uint32_t feedback_tick);
can_status_t Tone_Selector_Send(void);

#endif
