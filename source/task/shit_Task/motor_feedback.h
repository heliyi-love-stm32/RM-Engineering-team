#ifndef MOTOR_FEEDBACK_H
#define MOTOR_FEEDBACK_H

#include "motor_basic.h"

#define MOTOR_FEEDBACK_TIMEOUT_MS 50U

typedef struct
{
    uint32_t last_tick;
    uint8_t count;
    uint8_t valid;
} motor_feedback_t;

/* CAN 计数是 8 位，255 → 0 同样表示新帧。重复读同一帧不刷新时间。 */
static inline uint8_t Motor_Feedback_Update(motor_feedback_t *feedback,
                                            const can_msg_t *msg, uint32_t now)
{
    if (msg->cnt != feedback->count)
    {
        feedback->count = msg->cnt;
        feedback->last_tick = now;
        feedback->valid = (msg->len == FDCAN_DLC_BYTES_8);
    }
    else if ((now - feedback->last_tick) >= MOTOR_FEEDBACK_TIMEOUT_MS)
    {
        feedback->valid = 0U;
    }
    return feedback->valid;
}

#endif
