#include "Remote_control.h"
#include "DBusSys.h"
#include "Gimbal_Control.h"
#include "dm_guard.h"
#include "remote_gimbal.h"
#include "remote_group.h"
#include "can_api.h"
#include "twin_tx.h"

static dm_guard_t axis_guard[2];
static uint8_t tracking[2];
#if REMOTE_DM5_INSTALLED
static uint8_t axis_tx_slot;
#endif
static uint32_t neutral_since[2];
#define NEUTRAL_DELAY_MS 50U

/* 保留原有 Watch 变量，发送结果取自实际 HAL 入队结果。 */
volatile uint32_t DM_Debug_MIT_TxOk[2], DM_Debug_MIT_TxError[2];
volatile uint32_t DM_Debug_EnableRetry[2], DM_Debug_EnableAttempt[2];
volatile uint8_t DM_Debug_EnableStatus[2], DM_Debug_ErrorCode[2], DM_Debug_GuardState[2];
volatile uint32_t DM_Debug_FeedbackCount[2], DM_Debug_ProtectionTrips[2];
volatile float DM_Debug_StickInput[2], DM_Debug_FeedbackAngle[2];
volatile float DM_Debug_TargetAngle[2], DM_Debug_VelocityFF[2];
volatile uint8_t DM_Debug_LastMITStatus[2];
volatile uint32_t DM_Debug_CAN1_TxFree, DM_Debug_CAN1_TxErrorCount, DM_Debug_CAN1_RxErrorCount;
volatile uint32_t DM_Debug_CAN1_BusOff, DM_Debug_CAN1_LastErrorCode;

uint8_t Remote_Control_Init(void)
{
    if (!DBus_Init()) return 0U;
    Remote_Group_Init();
    Remote_Gimbal_Init();
    for (uint8_t i = 0; i < 2; ++i)
    {
        DM_Guard_Init(&axis_guard[i], &DM4310_Motors[i]);
        tracking[i] = 0U;
        neutral_since[i] = HAL_GetTick();
    }
    return 1U;
}

static void reset_axis(uint8_t i, uint32_t now)
{
    Remote_Gimbal_Reset(i);
    tracking[i] = 0U;
    neutral_since[i] = now;
    DM_Debug_VelocityFF[i] = 0.0f;
    DM_Debug_TargetAngle[i] = 0.0f;
    DM_Guard_Request(&axis_guard[i], now, 0U);
}

/* 单轴 1 ms 周期步进。顺序为：刷新守护状态机并镜像调试量 -> 安全门控 -> 回中门控
 * -> 使能门控 -> 运行控制 -> 发送 MIT 帧。任一环节失败都复位本轴并立即返回，
 * 两轴各自独立，互不牵连。 */
static void axis_step(uint8_t i, int16_t stick, uint8_t online, uint8_t centered, uint32_t now)
{
    dm_guard_t *g = &axis_guard[i];
    DM_motor_t *motor = g->motor;
    uint8_t healthy = DM_Guard_Refresh(g, now, Can_Bus_Healthy(CAN1_PORT));
    /* 调试镜像：每周期无条件刷新；无有效反馈时错误码填 0xFF，与真实的 0 号错误区分。 */
    DM_Debug_FeedbackCount[i] = g->rx.count;
    DM_Debug_FeedbackAngle[i] = motor->motor_msg.motor_angle;
    DM_Debug_ErrorCode[i] = g->rx.valid ? (uint8_t)motor->error_code : 0xFFU;
    DM_Debug_StickInput[i] = online ? Remote_Gimbal_Normalize_Stick(stick) : 0.0f;

    /* 一级门控：总线或电机不健康、遥控离线，或首次接管时摇杆未回中、电机不允许重新使能，
     * 一律停机复位。tracking 已置位说明此前正在运行，故计一次保护触发。 */
    if (!healthy || !online || (!tracking[i] && (!centered || !Remote_Gimbal_Can_Rearm(i, motor))))
    {
        if (tracking[i]) DM_Debug_ProtectionTrips[i]++;
        reset_axis(i, now);
        return;
    }
    /* 二级门控：回中须持续 NEUTRAL_DELAY_MS，且延时届满后仍须有新帧确认，
     * 禁止把停收后的静默时间当成回中。此阶段只请求失能，保持已确认的停机态。 */
    if (!tracking[i] && (now - neutral_since[i] < NEUTRAL_DELAY_MS ||
                         (g->state == DM_STOP_CONFIRMED && !DBus_New_Confirmation())))
    {
        DM_Guard_Request(g, now, 0U);
        return;
    }

    /* 三级门控：请求使能。仅在尝试次数真正变化时计数，retry 标记本次为重试而非首次。 */
    uint32_t attempts = g->attempts;
    uint8_t retry = g->state == DM_ENABLE_PENDING;
    DM_Guard_Request(g, now, 1U);
    if (g->state == DM_ENABLE_PENDING && attempts != g->attempts)
    {
        DM_Debug_EnableAttempt[i]++;
        DM_Debug_EnableRetry[i] += retry;
        DM_Debug_EnableStatus[i] = (uint8_t)g->last_status;
    }
    /* 尚未进入 RUNNING 时清空控制量，避免沿用上一周期的旧目标发帧，下周期继续使能流程。 */
    if (g->state != DM_RUNNING)
    {
        Remote_Gimbal_Reset(i);
        return;
    }

    remote_gimbal_cmd_t cmd;
    /* 控制层自行判定越界或异常时同样按保护复位，本帧不发送。 */
    if (!Remote_Gimbal_Step(i, motor, stick, now, &cmd))
    {
        DM_Debug_ProtectionTrips[i]++;
        reset_axis(i, now);
        return;
    }
#if REMOTE_DM5_INSTALLED
    /* 共用 CAN1 时两轴交错发送周期 MIT 帧。控制计算、停机和首次接管仍每周期处理。 */
    if (tracking[i] && axis_tx_slot != i)
        return;
#endif
    can_status_t sent = MIT_CtrlMotorDM(motor, cmd.position, cmd.velocity_ff, cmd.kp, cmd.kd, 0.0f);
    /* 入队失败不重试，直接复位本轴，由下一周期重新走完整接管流程。 */
    DM_Debug_LastMITStatus[i] = (uint8_t)sent;
    if (sent != CAN_OK)
    {
        DM_Debug_MIT_TxError[i]++;
        reset_axis(i, now);
        return;
    }
    /* 首次发送成功才置 tracking，此后本轴才参与 CAN1 时隙轮转的发送跳过判定。 */
    tracking[i] = 1U;
    DM_Debug_MIT_TxOk[i]++;
    DM_Debug_TargetAngle[i] = cmd.position;
    DM_Debug_VelocityFF[i] = cmd.velocity_ff;
}

void Remote_Control_Step(void)
{
    DBus_Refresh();
    uint8_t sw = DBus_Stable_Switch();
    uint8_t centered = DBus_Sticks_Centered();
    uint8_t allow_recovery = (sw == 3U && remoter.sw1 == 3U && centered);
    uint32_t now = HAL_GetTick();

    Can_Bus_Service(CAN1_PORT, allow_recovery);//处理 CAN1 帧
    Can_Bus_Service(CAN2_PORT, allow_recovery);//处理 CAN2 帧
    Can_Bus_Service(CAN3_PORT, allow_recovery);
    Twin_Tx_Step(now, DBus_Sticks_Fresh(), remoter.ch4, remoter.ch3);
    const volatile can_bus_diagnostics_t *diag = &Can_Bus_Diagnostics[CAN1_PORT];
    DM_Debug_CAN1_TxFree = diag->tx_free;
    DM_Debug_CAN1_TxErrorCount = diag->tx_error_count;
    DM_Debug_CAN1_RxErrorCount = diag->rx_error_count;
    DM_Debug_CAN1_BusOff = diag->bus_off;
    DM_Debug_CAN1_LastErrorCode = diag->last_error_code;

    Remote_Group_Step(sw, remoter.sw1, now);
    /* 3、4 号各自按遥控和电机反馈接管，不依赖 5 号或双轮的运行状态。 */
    axis_step(0U, remoter.ch1, sw != 0U, centered, now);
    axis_step(1U, remoter.ch2, sw != 0U, centered, now);
#if REMOTE_DM5_INSTALLED
    /* 按任务次数轮换，某一周期跨越两个 tick 也不会让某轴长期失去发送机会。 */
    axis_tx_slot ^= 1U;
#endif
    DM_Debug_GuardState[0] = (uint8_t)axis_guard[0].state;
    DM_Debug_GuardState[1] = (uint8_t)axis_guard[1].state;
}