#include "remote_group.h"
#include "friction_wheel.h"
#include "tone_selector.h"
#include "dm_guard.h"
#include "can_api.h"

#define SWITCH_UP 1U
#define SWITCH_DOWN 2U
#define SWITCH_MIDDLE 3U
#define RECOVERY_PREPARE_MS 500U
#define FAILURE_LIMIT 2U

volatile group_state_t Group_State;
volatile group_fault_t Group_Fault;
volatile uint8_t Group_WheelsRunning;
volatile uint8_t Group_WheelFault, Group_Failures, Group_DM5State, Group_WheelsStopped;
static dm_guard_t selector;
static uint8_t previous_switch;
static uint8_t previous_raw, down_allowed;
static uint32_t recovery_start;

/* 1、2 号的运行锁存与 5 号状态分开。5 号超时及反向排障不复位双轮 PI。 */
static void stop_group(group_fault_t reason)
{
    Group_WheelsRunning = 0U;
    Group_State = reason == GROUP_NO_FAULT ? GROUP_IDLE : GROUP_FAULT;
    Group_Fault = reason;
}

static uint8_t selector_requested(void)
{
    return Group_State == GROUP_STARTING || Group_State == GROUP_READY ||
           Group_State == GROUP_MANUAL_REARM || Group_State == GROUP_FORWARD ||
           Group_State == GROUP_FAULT_REARM ||
           Group_State == GROUP_FAULT_REVERSE;
}

static void selector_fault(group_fault_t reason)
{
    Group_Fault = reason;
    Group_State = Group_Failures >= FAILURE_LIMIT ? GROUP_LOCKED : GROUP_SELECTOR_FAULT;
}

static void failed_step(group_fault_t reason)
{
    if (Group_Failures < FAILURE_LIMIT) Group_Failures++;
    selector_fault(reason);
}

void Remote_Group_Init(void)
{
    Group_State = GROUP_IDLE;
    Group_Fault = GROUP_NO_FAULT;
    Group_WheelFault = WHEEL_OK;
    Group_Failures = previous_switch = 0U;
    previous_raw = down_allowed = 0U;
    Group_DM5State = DM_STOP_PENDING;
    Group_WheelsStopped = Group_WheelsRunning = 0U;
    Friction_Wheel_Init();
    DM_Guard_Init(&selector, &Tone_Selector_Motor);
}

/* 中档到下档必须发生在本次双轮达速之后。提前下拨不缓存、不补执行。 */
static void update_motion(uint8_t down, uint32_t now)
{
    switch (Group_State)
    {
    case GROUP_STARTING:
        if (Friction_Wheel_Ready() && selector.state == DM_RUNNING)
            Group_State = GROUP_READY;
        break;
    case GROUP_SELECTOR_FAULT:
        if (down && Friction_Wheel_Ready() && selector.state == DM_STOP_CONFIRMED)
        {
            Group_State = GROUP_MANUAL_REARM;
            Group_Fault = GROUP_NO_FAULT;
        }
        break;
    case GROUP_READY:
    case GROUP_MANUAL_REARM:
        if (Group_State == GROUP_MANUAL_REARM && !Friction_Wheel_Ready())
            selector_fault(GROUP_DM5_FAULT);
        else if ((down || Group_State == GROUP_MANUAL_REARM) &&
                 Friction_Wheel_Ready() && selector.state == DM_RUNNING)
        {
            if (Tone_Selector_Start(0U, now))
                Group_State = GROUP_FORWARD;
            else
                selector_fault(GROUP_POSITION_LIMIT);
        }
        break;
    case GROUP_FORWARD:
        if (Tone_Selector_Reached(now))
        {
            Group_Failures = 0U;
            Group_State = GROUP_READY;  /* 保持双轮 30 RPM，等下一次独立下拨。 */
        }
        else if (Tone_Selector_Timeout(now))
        {
            failed_step(GROUP_FORWARD_TIMEOUT);
            if (Group_Failures < FAILURE_LIMIT)
            {
                /* 只撤销 5 号普通输出，确认失能后允许一次反向排障。 */
                Group_State = GROUP_FAULT_STOPPING;
                recovery_start = now;
            }
        }
        break;
    case GROUP_FAULT_STOPPING:
    case GROUP_FAULT_REARM:
        if (now - recovery_start >= RECOVERY_PREPARE_MS)
            selector_fault(GROUP_RECOVERY_TIMEOUT);
        else if (Group_State == GROUP_FAULT_STOPPING && selector.state == DM_STOP_CONFIRMED)
            Group_State = GROUP_FAULT_REARM;
        else if (Group_State == GROUP_FAULT_REARM && selector.state == DM_RUNNING)
        {
            if (Tone_Selector_Start(1U, now))
                Group_State = GROUP_FAULT_REVERSE;
            else
                selector_fault(GROUP_POSITION_LIMIT);
        }
        break;
    case GROUP_FAULT_REVERSE:
        if (Tone_Selector_Reached(now))
            selector_fault(GROUP_FORWARD_TIMEOUT);  /* 排障结束，禁止自行恢复正转。 */
        else if (Tone_Selector_Timeout(now))
            failed_step(GROUP_REVERSE_TIMEOUT);
        break;
    default:
        break;
    }
}

void Remote_Group_Step(uint8_t sw, uint8_t raw_sw, uint32_t now)
{
    uint8_t up = previous_switch == SWITCH_MIDDLE && sw == SWITCH_UP;
    wheel_fault_t wheels = Friction_Wheel_Refresh(now);
    /* 从下拨的首帧开始就应已放行，不能在三帧确认期间补齐转速条件。 */
    if (!sw || raw_sw != SWITCH_DOWN || !Friction_Wheel_Ready())
        down_allowed = 0U;
    else if (previous_raw != SWITCH_DOWN)
        down_allowed = previous_switch == SWITCH_MIDDLE &&
                       (Group_State == GROUP_READY || Group_State == GROUP_SELECTOR_FAULT);
    uint8_t down = down_allowed && previous_switch == SWITCH_MIDDLE && sw == SWITCH_DOWN;
    previous_switch = sw;
    previous_raw = sw ? raw_sw : 0U;
    uint8_t bus_ok = Can_Bus_Healthy(CAN1_PORT);
    uint8_t dm_ok = !REMOTE_3508_TEST_ONLY &&
                    DM_Guard_Refresh(&selector, now, Can_Bus_Healthy(CAN2_PORT));
    if (Group_WheelsRunning && (!sw || !bus_ok || wheels != WHEEL_OK))
    {
        if (!sw) stop_group(GROUP_REMOTE_LOST);
        else if (!bus_ok) stop_group(GROUP_BUS_FAULT);
        else
        {
            Group_WheelFault = (uint8_t)wheels;
            stop_group(GROUP_WHEEL_FAULT);
        }
    }
    else if (up && Group_WheelsRunning)
    {
        stop_group(GROUP_NO_FAULT);  /* 运行中再次上拨也可打断反转排障。 */
    }
    else if (up && bus_ok && wheels == WHEEL_OK && Friction_Wheel_Stopped() &&
             (REMOTE_3508_TEST_ONLY || (dm_ok && selector.state == DM_STOP_CONFIRMED)))
    {
        /* 故障后必须有新的人工启动边沿。解除锁定不自动重放旧的下拨。 */
        if (Group_Failures >= FAILURE_LIMIT) Group_Failures = 0U;
        Group_Fault = GROUP_NO_FAULT;
        Group_WheelFault = WHEEL_OK;
        Friction_Wheel_Start(now);
        Group_WheelsRunning = 1U;
        Group_State = GROUP_STARTING;
    }
    else if (REMOTE_3508_TEST_ONLY)
    {
        /* 不进入 5 号状态机。未收到失能回执时仍保留 DM_STOP_PENDING。 */
        if (Group_WheelsRunning && Friction_Wheel_Ready())
            Group_State = GROUP_WHEELS_ONLY_READY;
        else if (up && !bus_ok)
            stop_group(GROUP_BUS_FAULT);
        else if (up && wheels != WHEEL_OK)
        {
            Group_WheelFault = (uint8_t)wheels;
            stop_group(GROUP_WHEEL_FAULT);
        }
    }
    else if (Group_WheelsRunning && !dm_ok)
    {
        if (Group_State != GROUP_SELECTOR_FAULT && Group_State != GROUP_LOCKED)
            selector_fault(GROUP_DM5_FAULT);
    }
    else
    {
        update_motion(down, now);
    }

    can_status_t result = Friction_Wheel_Control(Group_WheelsRunning, now);
    if (result != CAN_OK && Group_WheelsRunning)
    {
        Group_WheelFault = WHEEL_SEND_FAILED;
        stop_group(GROUP_TX_FAULT);
        Friction_Wheel_Control(0U, now);
    }

    Group_WheelsStopped = Friction_Wheel_Stopped();
    if (REMOTE_3508_TEST_ONLY) return;

    uint8_t enable = selector_requested();
    DM_Guard_Request(&selector, now, enable);
    if (enable && selector.state == DM_RUNNING)
    {
        can_status_t sent;
        if (Group_State == GROUP_FORWARD || Group_State == GROUP_FAULT_REVERSE)
            sent = Tone_Selector_Send();
        else
            sent = PosSpeed_CtrlMotorDM(&Tone_Selector_Motor,
                                        Tone_Selector_Motor.motor_msg.motor_angle, 0.0f);
        if (sent != CAN_OK)
        {
            selector_fault(GROUP_TX_FAULT);
            DM_Guard_Request(&selector, now, 0U);
        }
    }
    Group_DM5State = (uint8_t)selector.state;
}
