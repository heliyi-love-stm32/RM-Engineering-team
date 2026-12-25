#include "remote_gimbal.h"
#include "DBusSys.h"
#include <math.h>

#define DM_REMOTE_AXIS_COUNT 2U
#define DM_REMOTE_MAX_SPEED_RAD_S 1.5f
#define DM_REMOTE_VELOCITY_FF_GAIN 0.8f
#define DM_REMOTE_LIMIT_RAD 1.04719755f
#define DM_REMOTE_MAX_ERROR_RAD 0.20f
#define DM_REMOTE_TAKEOVER_MS 200U
#define DM_REMOTE_MAX_STEP_MS 10U
#define DM_REMOTE_KP 10.0f
#define DM_REMOTE_KD 1.0f

typedef struct
{
    float center;
    float target;
    uint32_t last_tick;
    uint32_t takeover_ms;
    uint8_t center_initialized;
    uint8_t dm_target_initialized;
} remote_axis_t;

/* 下标 0、1 分别对应 DM3、DM4。 */
static remote_axis_t axes[DM_REMOTE_AXIS_COUNT];

void Remote_Gimbal_Init(void)
{
    for (uint8_t i = 0; i < DM_REMOTE_AXIS_COUNT; ++i)
    {
        axes[i] = (remote_axis_t){0};
    }
}

void Remote_Gimbal_Reset(uint8_t i)
{
    if (i < DM_REMOTE_AXIS_COUNT)
    {
        axes[i].dm_target_initialized = 0U;
        axes[i].target = 0.0f;
        axes[i].takeover_ms = 0U;
    }
}

float Remote_Gimbal_Normalize_Stick(int16_t stick)
{
    if ((stick >= -REMOTE_GIMBAL_DEADZONE) && (stick <= REMOTE_GIMBAL_DEADZONE))
    {
        return 0.0f;
    }
    if (stick >= Remoter_CHMAX)
    {
        return 1.0f;
    }
    if (stick <= -Remoter_CHMAX)
    {
        return -1.0f;
    }
    int16_t offset = (stick > 0) ? REMOTE_GIMBAL_DEADZONE : -REMOTE_GIMBAL_DEADZONE;
    return (float)(stick - offset) / (float)(Remoter_CHMAX - REMOTE_GIMBAL_DEADZONE);
}

uint8_t Remote_Gimbal_Can_Rearm(uint8_t i, const DM_motor_t *motor)
{
    if ((i >= DM_REMOTE_AXIS_COUNT) ||
        ((motor->error_code != Motor_DM_DISABLE) && (motor->error_code != MOTOR_DM_ENABLE)))
    {
        return 0U;
    }

    const remote_axis_t *axis = &axes[i];
    float position = motor->motor_msg.motor_angle;
    float measured_speed = motor->motor_msg.motor_speed;
    float pmax = motor->tmp.PMAX;
    float vmax = motor->tmp.VMAX;
    /* 反馈速度为 12 位，给超速跳闸保留一个量化步长，轨迹上限仍为 1.5 rad/s。 */
    if (!isfinite(position) || !isfinite(measured_speed) ||
        !isfinite(pmax) || !isfinite(vmax) || (pmax <= 0.0f) || (vmax < DM_REMOTE_MAX_SPEED_RAD_S) ||
        (fabsf(position) > pmax) ||
        (fabsf(measured_speed) > DM_REMOTE_MAX_SPEED_RAD_S + (2.0f * vmax) / 4095.0f))
    {
        return 0U;
    }
    return !axis->center_initialized ||
           ((position >= axis->center - DM_REMOTE_LIMIT_RAD) &&
            (position <= axis->center + DM_REMOTE_LIMIT_RAD));
}

uint8_t Remote_Gimbal_Step(uint8_t i, const DM_motor_t *motor, int16_t stick,
                           uint32_t now, remote_gimbal_cmd_t *cmd)
{
    *cmd = (remote_gimbal_cmd_t){0};
    if (!Remote_Gimbal_Can_Rearm(i, motor) || (motor->error_code != MOTOR_DM_ENABLE) ||
        (stick < -Remoter_CHMAX) || (stick > Remoter_CHMAX))
    {
        Remote_Gimbal_Reset(i);
        return 0U;
    }

    remote_axis_t *axis = &axes[i];
    float position = motor->motor_msg.motor_angle;
    float measured_speed = motor->motor_msg.motor_speed;
    float pmax = motor->tmp.PMAX;
    float input = Remote_Gimbal_Normalize_Stick(stick);
    if (axis->dm_target_initialized == 0U)
    {
        if (input != 0.0f)
        {
            return 0U;
        }
        if (axis->center_initialized == 0U)
        {
            axis->center = position;
            axis->center_initialized = 1U;
        }
        /* 重新接管只同步当前实测角，不平移上电中心，也不补算故障期间的积分。 */
        axis->target = position;
        axis->last_tick = now;
        axis->takeover_ms = 0U;
        axis->dm_target_initialized = 1U;
    }

    float lower = axis->center - DM_REMOTE_LIMIT_RAD;
    float upper = axis->center + DM_REMOTE_LIMIT_RAD;
    if (fabsf(axis->target - position) > DM_REMOTE_MAX_ERROR_RAD)
    {
        Remote_Gimbal_Reset(i);
        return 0U;
    }

    /* MIT 位置编码向下取整，负向限位留一个码距，确保解码结果在原范围内。 */
    lower = (lower <= -pmax) ? -pmax : lower + (2.0f * pmax) / 65535.0f;
    upper = (upper > pmax) ? pmax : upper;

    uint32_t dt_ms = now - axis->last_tick;
    axis->last_tick = now;
    if (dt_ms > DM_REMOTE_MAX_STEP_MS)
    {
        dt_ms = DM_REMOTE_MAX_STEP_MS;
    }
    axis->takeover_ms += dt_ms;
    if (axis->takeover_ms > DM_REMOTE_TAKEOVER_MS)
    {
        axis->takeover_ms = DM_REMOTE_TAKEOVER_MS;
    }

    /* 以同一系数提升位置环增益、目标角变化率和前馈，接管第一帧均为零。 */
    float gain = (float)axis->takeover_ms / (float)DM_REMOTE_TAKEOVER_MS;
    float speed = DM_REMOTE_MAX_SPEED_RAD_S * input * gain;
    float target = axis->target + speed * (0.001f * (float)dt_ms);
    if (target < lower)
    {
        target = lower;
    }
    else if (target > upper)
    {
        target = upper;
    }
    if (fabsf(target - position) > DM_REMOTE_MAX_ERROR_RAD)
    {
        Remote_Gimbal_Reset(i);
        return 0U;
    }
    axis->target = target;

    /* 触及位置或速度边界时只撤掉同方向前馈，允许向内退出。 */
    if (((speed > 0.0f) && ((target >= upper) || (position >= upper) ||
                            (measured_speed >= DM_REMOTE_MAX_SPEED_RAD_S))) ||
        ((speed < 0.0f) && ((target <= lower) || (position <= lower) ||
                            (measured_speed <= -DM_REMOTE_MAX_SPEED_RAD_S))))
    {
        speed = 0.0f;
    }
    cmd->position = target;
    cmd->velocity_ff = DM_REMOTE_VELOCITY_FF_GAIN * speed;
    cmd->kp = DM_REMOTE_KP * gain;
    cmd->kd = DM_REMOTE_KD * gain;
    return 1U;
}
