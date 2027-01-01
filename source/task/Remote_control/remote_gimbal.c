#include "remote_gimbal.h"
#include "DBusSys.h"
#include <math.h>

#define DM_REMOTE_AXIS_COUNT 2U
#define DM_REMOTE_MAX_SPEED_RAD_S 1.5f
#define DM_REMOTE_VELOCITY_FF_GAIN 0.8f
#define DM_REMOTE_LIMIT_RAD 1.04719755f
#define DM_REMOTE_MAX_ERROR_RAD 0.20f
#define DM_REMOTE_RECOVERY_MS 100U
#define DM_MILD_RECOVERY_MS 150U
#define DM_MILD_SPEED_RAD_S 1.56f
#define DM_MILD_ERROR_RAD 0.22f
#define DM_REMOTE_TAKEOVER_MS 200U
#define DM_REMOTE_MAX_STEP_MS 10U
#define DM_REMOTE_KP 10.0f
#define DM_REMOTE_KD 1.0f
#define DM_PITCH_AXIS 1U  /* DM4 */
#define DM_PITCH_GAIN_SCALE 3.0f/* DM4 位置环增益放大，避免俯仰轴在重力下慢速下垂。 */

/* MIT 中位置项与速度项共享同一驱动力。限制目标领先量，避免摇杆积分跑远。 */
#define DM_REMOTE_LEAD_RAD (DM_REMOTE_MAX_SPEED_RAD_S * DM_REMOTE_KD / DM_REMOTE_KP)

typedef struct
{
    float center;
    float target;
    uint32_t last_tick;
    uint32_t takeover_ms;
    uint32_t violation_since;
    uint8_t recovering;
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
        axes[i].recovering = 0U;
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

static uint8_t valid_feedback(const DM_motor_t *motor)
{
    if (!motor) return 0U;
    float pmax = motor->tmp.PMAX;
    float vmax = motor->tmp.VMAX;
    float position = motor->motor_msg.motor_angle;
    float speed = motor->motor_msg.motor_speed;
    return isfinite(pmax) && isfinite(vmax) && pmax > 0.0f &&
           vmax >= DM_REMOTE_MAX_SPEED_RAD_S && isfinite(position) &&
           isfinite(speed) && fabsf(position) <= pmax && fabsf(speed) <= vmax;
}

static uint8_t overspeed(const DM_motor_t *motor)
{
    /* 12 位速度反馈留一个量化步长，命令仍限制在 1.5 rad/s。 */
    return fabsf(motor->motor_msg.motor_speed) >
           DM_REMOTE_MAX_SPEED_RAD_S + 2.0f * motor->tmp.VMAX / 4095.0f;
}

uint8_t Remote_Gimbal_Can_Rearm(uint8_t i, const DM_motor_t *motor)
{
    if (i >= DM_REMOTE_AXIS_COUNT || !valid_feedback(motor) || overspeed(motor) ||
        (motor->error_code != Motor_DM_DISABLE && motor->error_code != MOTOR_DM_ENABLE))
        return 0U;

    const remote_axis_t *axis = &axes[i];
    float position = motor->motor_msg.motor_angle;
    return !axis->center_initialized ||
           ((position >= axis->center - DM_REMOTE_LIMIT_RAD) &&
            (position <= axis->center + DM_REMOTE_LIMIT_RAD));
}

uint8_t Remote_Gimbal_Step(uint8_t i, const DM_motor_t *motor, int16_t stick,
                           uint32_t now, remote_gimbal_cmd_t *cmd)
{
    *cmd = (remote_gimbal_cmd_t){0};
    if (i >= DM_REMOTE_AXIS_COUNT || !valid_feedback(motor) || motor->error_code != MOTOR_DM_ENABLE ||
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
        if (input != 0.0f || !Remote_Gimbal_Can_Rearm(i, motor))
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
    /* 接管后的短时超调由阻尼消化。只有连续失去跟踪才交给上层停机；
     * 反馈失效、电机异常、总线和遥控故障不经过此计时。 */
    float tracking_error = fabsf(axis->target - position);
    uint32_t recovery_ms = (fabsf(measured_speed) <= DM_MILD_SPEED_RAD_S &&
                            tracking_error <= DM_MILD_ERROR_RAD &&
                            position >= lower && position <= upper)
                           ? DM_MILD_RECOVERY_MS : DM_REMOTE_RECOVERY_MS;
    if (overspeed(motor) || tracking_error > DM_REMOTE_MAX_ERROR_RAD)
    {
        if (!axis->recovering)
        {
            axis->recovering = 1U;
            axis->violation_since = now;
        }
        else if (now - axis->violation_since >= recovery_ms)
        {
            Remote_Gimbal_Reset(i);
            return 0U;
        }
    }
    else
        axis->recovering = 0U;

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
    //float speed = DM_REMOTE_MAX_SPEED_RAD_S * input * gain;
    float speed = ((i == 0U) ? -DM_REMOTE_MAX_SPEED_RAD_S : DM_REMOTE_MAX_SPEED_RAD_S) * input * gain;
    /* 优先阻止继续向外推进，反向摇杆随时可退出边界。
     * 实测角因惯性越界时，绝不扩大软限位或把中心移到新位置。 */
    if ((speed > 0.0f && (position >= upper || measured_speed >= DM_REMOTE_MAX_SPEED_RAD_S)) ||
        (speed < 0.0f && (position <= lower || measured_speed <= -DM_REMOTE_MAX_SPEED_RAD_S)))
        speed = 0.0f;

    float target = axis->target + speed * (0.001f * (float)dt_ms);
    /* 饱和时冻结同方向的积分，外力推轴也不会让目标角突然跳变。 */
    if (speed > 0.0f)
        target = fminf(target, fmaxf(axis->target, position + DM_REMOTE_LEAD_RAD));
    else if (speed < 0.0f)
        target = fmaxf(target, fminf(axis->target, position - DM_REMOTE_LEAD_RAD));
    axis->target = fminf(upper, fmaxf(lower, target));
    if ((speed > 0.0f && axis->target >= upper) ||
        (speed < 0.0f && axis->target <= lower))
        speed = 0.0f;

    /* 位置误差较大时逐步减少同向前馈并限制比例项，保留反向前馈和阻尼。 */
    float error = axis->target - position;
    float kp = DM_REMOTE_KP;
    if (fabsf(error) > DM_REMOTE_LEAD_RAD)
        kp *= DM_REMOTE_LEAD_RAD / fabsf(error);
    float ff = DM_REMOTE_VELOCITY_FF_GAIN * speed;
    if (ff * error > 0.0f)
    {
        float room = fmaxf(0.0f, DM_REMOTE_MAX_SPEED_RAD_S - fabsf(error) * DM_REMOTE_KP / DM_REMOTE_KD);
        ff = copysignf(fminf(fabsf(ff), room), ff);
    }

    cmd->position = axis->target;
    cmd->velocity_ff = ff;
    /* Scale both MIT terms together to preserve the lead and speed limits. */
    float drive_gain = (i == DM_PITCH_AXIS) ? gain * DM_PITCH_GAIN_SCALE : gain;
    cmd->kp = kp * drive_gain;
    cmd->kd = DM_REMOTE_KD * drive_gain;
    return 1U;
}
