#include "dm_guard.h"

#define DM_RETRY_MS 20U
#define DM_ENABLE_TIMEOUT_MS 250U
#define DM_CONFIRM_FRAMES 2U

static void begin_request(dm_guard_t *g, dm_guard_state_t state, uint32_t now)
{
    g->state = state;
    g->since = now;
    g->tried = 0U;
    g->accepted = 0U;
    g->confirmations = 0U;
}

void DM_Guard_Init(dm_guard_t *g, DM_motor_t *motor)
{
    *g = (dm_guard_t){0};
    g->motor = motor;
    g->enable_timeout_ms = DM_ENABLE_TIMEOUT_MS;
    begin_request(g, DM_STOP_PENDING, HAL_GetTick());
}

uint8_t DM_Guard_Refresh(dm_guard_t *g, uint32_t now, uint8_t bus_ok)
{
    DM_motor_t *m = g->motor;
    const can_msg_t *msg = &m->motor_msg.can_msg;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t updated = (g->rx.count != msg->cnt);
    if (Motor_Feedback_Update(&g->rx, msg, now) && updated)
    {
        /* 共享总线上同时核对反馈帧中的电机编号，避免其他设备误确认。 */
        if ((msg->data[0] & 0x0FU) != (m->can_cfg.id & 0x0FU))
            g->rx.valid = 0U;
        else
            Motor_DM_Refresh(m);
    }
    __set_PRIMASK(mask);

    if (!bus_ok || !g->rx.valid ||
        (m->error_code != Motor_DM_DISABLE && m->error_code != MOTOR_DM_ENABLE))
    {
        if (g->state != DM_STOP_PENDING)
        {
            begin_request(g, DM_STOP_PENDING, now);
        }
        g->confirmations = 0U;
        if (!bus_ok)
        {
            g->accepted = 0U;
        }
        return 0U;
    }

    if ((g->state == DM_RUNNING && m->error_code != MOTOR_DM_ENABLE) ||
        (g->state == DM_STOP_CONFIRMED && m->error_code != Motor_DM_DISABLE) ||
        (g->state == DM_ENABLE_PENDING && now - g->since >= g->enable_timeout_ms))
    {
        begin_request(g, DM_STOP_PENDING, now);
        return 0U;
    }

    /* 入队不等于执行。只接受首次成功入队之后新收到的两帧一致状态。 */
    if ((g->state == DM_STOP_PENDING || g->state == DM_ENABLE_PENDING) &&
        g->accepted && updated && g->rx.count != g->baseline)
    {
        uint8_t stopping = (g->state == DM_STOP_PENDING);
        DM_motor_error_t expected = stopping ? Motor_DM_DISABLE : MOTOR_DM_ENABLE;
        g->baseline = g->rx.count;
        if (m->error_code != expected)
        {
            g->confirmations = 0U;
        }
        else if (++g->confirmations >= DM_CONFIRM_FRAMES)
        {
            g->state = stopping ? DM_STOP_CONFIRMED : DM_RUNNING;
        }
    }
    return 1U;
}

void DM_Guard_Request(dm_guard_t *g, uint32_t now, uint8_t enable)
{
    if (!enable && (g->state == DM_RUNNING || g->state == DM_ENABLE_PENDING))
    {
        begin_request(g, DM_STOP_PENDING, now);
    }
    else if (enable && g->state == DM_STOP_CONFIRMED)
    {
        begin_request(g, DM_ENABLE_PENDING, now);
    }

    /* 部分电机按请求回复。已失能时也低频轮询，避免反馈超时反复打断下一次启动。 */
    if (g->state == DM_RUNNING)
    {
        return;
    }
    if (g->tried && now - g->last_try < DM_RETRY_MS)
    {
        return;
    }
    g->tried = 1U;
    g->last_try = now;
    g->attempts++;
    g->last_status = g->state == DM_ENABLE_PENDING ?
                     Motor_DM_Enable(g->motor) : Motor_DM_Disable(g->motor);
    if (g->last_status != CAN_OK)
    {
        g->failures++;
    }
    else if (!g->accepted)
    {
        g->baseline = g->motor->motor_msg.can_msg.cnt;
        g->accepted = 1U;
    }
}
