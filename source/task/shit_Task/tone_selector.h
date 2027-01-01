#ifndef TONE_SELECTOR_H
#define TONE_SELECTOR_H

#include "motor_DM.h"

extern DM_motor_t Tone_Selector_Motor;
uint8_t Tone_Selector_RegisterReply(const can_msg_t *slot, const uint8_t *data, uint8_t len);
typedef enum
{
    TONE_POSITION_MISSING,
    TONE_POSITION_VALID,
    TONE_POSITION_PENDING, /* 单帧异常，暂不更新目标或切换动作。 */
    TONE_POSITION_FAULT
} tone_position_t;

tone_position_t Tone_Selector_Poll(uint32_t now, uint8_t poll, uint8_t check_target);
uint8_t Tone_Selector_Fresh(uint32_t now);
uint8_t Tone_Selector_Start(uint8_t reverse, uint32_t now);
uint8_t Tone_Selector_Reached(uint32_t now);
uint8_t Tone_Selector_Timeout(uint32_t now);
uint8_t Tone_Selector_CanReverse(uint32_t now, uint32_t feedback_tick);
can_status_t Tone_Selector_Send(void);

#endif
