#ifndef REMOTE_GIMBAL_H
#define REMOTE_GIMBAL_H

#include "motor_DM.h"

#define REMOTE_GIMBAL_DEADZONE 30

typedef struct
{
    float position;
    float velocity_ff;
    float kp;
    float kd;
} remote_gimbal_cmd_t;

/* 仅上电初始化清除机械中心。故障、失联或失能时调用 Reset，保留原软限位。 */
void Remote_Gimbal_Init(void);
void Remote_Gimbal_Reset(uint8_t i);
float Remote_Gimbal_Normalize_Stick(int16_t stick);

/* 已确认反馈新鲜后、发使能帧前调用。只检查状态和实测值，不改变上电中心。 */
uint8_t Remote_Gimbal_Can_Rearm(uint8_t i, const DM_motor_t *motor);

/* 仅在遥控在线且反馈有效时调用。返回 0 时禁止发送普通 MIT 帧，交上层失能。 */
uint8_t Remote_Gimbal_Step(uint8_t i, const DM_motor_t *motor, int16_t stick,
                           uint32_t now, remote_gimbal_cmd_t *cmd);

#endif
