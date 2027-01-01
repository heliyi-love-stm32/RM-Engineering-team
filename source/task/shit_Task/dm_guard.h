#ifndef DM_GUARD_H
#define DM_GUARD_H

#include "motor_DM.h"
#include "motor_feedback.h"

typedef enum
{
    DM_STOP_PENDING = 0,  /* 上电时状态未知，必须主动确认失能。 */
    DM_STOP_CONFIRMED,
    DM_ENABLE_PENDING,
    DM_RUNNING
} dm_guard_state_t;

typedef struct
{
    DM_motor_t *motor;
    motor_feedback_t rx;
    dm_guard_state_t state;
    uint32_t since, last_try, attempts, failures;
    uint8_t tried, accepted, baseline, confirmations;
    can_status_t last_status;
    uint32_t enable_timeout_ms;
} dm_guard_t;

void DM_Guard_Init(dm_guard_t *guard, DM_motor_t *motor);
/* 先轮询反馈。返回 0 时本周期禁止运动，需请求失能。 */
uint8_t DM_Guard_Refresh(dm_guard_t *guard, uint32_t now, uint8_t bus_ok);
void DM_Guard_Request(dm_guard_t *guard, uint32_t now, uint8_t enable);

#endif
