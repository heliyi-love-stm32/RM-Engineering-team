#include "remote_group.h"
#include "main.h"
#include "friction_wheel.h"
#include "DBusSys.h"
#include "tone_selector.h"
#include "dm_guard.h"
#include "can_api.h"

#define SWITCH_UP 1U
#define SWITCH_DOWN 2U
#define SWITCH_MIDDLE 3U
#define BRUSH_POWER_SETTLE_MS 300U /* 上电检查通过也不会自动启动。 */
#define BRUSH_POWER_TIMEOUT_MS 2000U
#define SELECTOR_ENABLE_TIMEOUT_MS 400U
#define RECOVERY_PREPARE_MS 800U
#define FAILURE_LIMIT 2U

volatile group_state_t Group_State;
volatile group_fault_t Group_Fault;
volatile uint8_t Group_WheelsRunning;
volatile uint8_t Group_WheelFault, Group_Failures, Group_DM5State, Group_WheelsStopped;
typedef struct
{
    uint32_t since;
    uint8_t pending;
} motion_tx_t;

static uint8_t previous_switch;
static motion_tx_t wheel_tx;
#if REMOTE_DM5_INSTALLED
static dm_guard_t selector;
static uint8_t previous_raw, down_allowed;
static motion_tx_t selector_tx;
static uint32_t recovery_start;
#endif
volatile brush_command_t Brush_Command;
static uint8_t stop_armed;
volatile uint8_t Brush_RelayOn;
/* 上拨循环状态：继电器上电后等待并检查反馈；检查失败须回中解锁；
 * 在线检查成功后，wheels_started_once 记录本轮是否已启动过摩擦轮，
 * 用来区分“启动”边沿和“停机后切断继电器”边沿；power_off_pending
 * 则等待速度反馈确认停稳后再执行第四步断电。 */
static uint32_t brush_power_tick, startup_command_tick, power_off_command_tick;
static uint8_t startup_pending, startup_blocked, startup_verified;
static uint8_t wheels_started_once, startup_log_pending;
static uint8_t power_off_pending, power_off_log_pending;

/* 队列忙时丢弃当前帧，下一次根据新反馈重新计算。双轮和 5 号分别计时。
 * 仅持续阻塞满一个反馈超时窗口才报错，实际总线故障和停机指令不等待。 */
static uint8_t motion_tx_failed(can_status_t status, motion_tx_t *tx, uint32_t now)
{
    if (status != CAN_TX_BUSY || !Can_Bus_Healthy(CAN1_PORT))
    {
        tx->pending = 0U;
        return status != CAN_OK;
    }
    if (!tx->pending)
    {
        tx->since = now;
        tx->pending = 1U;
    }
    return now - tx->since >= MOTOR_FEEDBACK_TIMEOUT_MS;
}

static void brush_power(uint8_t on)
{
    HAL_GPIO_WritePin(BRUSH_RELAY_GPIO_Port, BRUSH_RELAY_Pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    Brush_RelayOn = on;
}

/* 1、2 号的运行锁存与 5 号状态分开。5 号超时及反向排障不复位双轮 PI。 */
static void stop_group(group_fault_t reason)
{
    if (reason != GROUP_NO_FAULT) Friction_Wheel_Abort();
    Group_WheelsRunning = 0U;
    Group_State = reason == GROUP_NO_FAULT ? GROUP_IDLE : GROUP_FAULT;
    Group_Fault = reason;
}

#if REMOTE_DM5_INSTALLED
static uint8_t selector_requested(void)
{
    /* 下拨前只轮询失能状态。正常完成后保持已到达的目标。 */
    return (Group_State == GROUP_READY && selector.state == DM_RUNNING) ||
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

#endif

void Remote_Group_Init(void)
{
    brush_power(0U);
    Group_State = GROUP_IDLE;
    Group_Fault = GROUP_NO_FAULT;
    Group_WheelFault = WHEEL_OK;
    Group_Failures = previous_switch = 0U;
    wheel_tx = (motion_tx_t){0};
#if REMOTE_DM5_INSTALLED
    previous_raw = down_allowed = 0U;
    selector_tx = (motion_tx_t){0};
    DM_Guard_Init(&selector, &Tone_Selector_Motor);
    selector.enable_timeout_ms = SELECTOR_ENABLE_TIMEOUT_MS;
#endif
    stop_armed = 0U;
    brush_power_tick = startup_command_tick = power_off_command_tick = 0U;
    startup_pending = startup_blocked = startup_verified = 0U;
    wheels_started_once = startup_log_pending = 0U;
    power_off_pending = power_off_log_pending = 0U;
    Brush_Command = (brush_command_t){0};
    Group_DM5State = REMOTE_DM5_INSTALLED ? DM_STOP_PENDING : GROUP_DM5_ABSENT;
    Group_WheelsStopped = Group_WheelsRunning = 0U;
    Friction_Wheel_Init();
}

#if REMOTE_DM5_INSTALLED
/* 中档到下档必须发生在本次双轮达速之后。提前下拨不缓存、不补执行。 */
static void update_motion(uint8_t down, uint32_t now)
{
    switch (Group_State)
    {
    case GROUP_SELECTOR_FAULT:
    case GROUP_READY:
        if (!down) break;
        Group_Fault = GROUP_NO_FAULT;
        if (selector.state == DM_STOP_CONFIRMED)
            Group_State = GROUP_MANUAL_REARM;
        else if (selector.state == DM_RUNNING)
        {
            if (Tone_Selector_Start(0U, now))
                Group_State = GROUP_FORWARD;
            else
                selector_fault(GROUP_POSITION_LIMIT);
        }
        break;
    case GROUP_MANUAL_REARM:
        if (!Friction_Wheel_Ready())
            selector_fault(GROUP_DM5_FAULT);
        else if (selector.state == DM_RUNNING)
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
            Group_State = GROUP_READY;  /* 保持双轮目标转速，等下一次独立下拨。 */
        }
        else if (Tone_Selector_Timeout(now))
        {
            failed_step(GROUP_FORWARD_TIMEOUT);
            if (Group_Failures < FAILURE_LIMIT && Friction_Wheel_Ready() &&
                Tone_Selector_CanReverse(now, selector.rx.last_tick))
            {
                /* 只撤销 5 号普通输出，确认失能后允许一次反向排障。 */
                Group_State = GROUP_FAULT_STOPPING;
                recovery_start = now;
            }
        }
        break;
    case GROUP_FAULT_STOPPING:
    case GROUP_FAULT_REARM:
        if (!Friction_Wheel_Ready() || !Tone_Selector_CanReverse(now, selector.rx.last_tick))
            selector_fault(GROUP_FORWARD_TIMEOUT);
        else if (now - recovery_start >= RECOVERY_PREPARE_MS)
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
            selector_fault(GROUP_REVERSE_TIMEOUT); /* 同一次下拨已在正转超时时计过一次失败。 */
        break;
    default:
        break;
    }
}

/* 5 号独立停机。使能确认、故障和停机按 1 ms 检查，重复位置帧限频。 */
static void selector_step(uint8_t down, tone_position_t position, uint32_t now)
{
    uint8_t valid = position == TONE_POSITION_VALID;
    uint8_t pending = position == TONE_POSITION_PENDING;
    if (Group_WheelsRunning)
    {
        if (valid)
            update_motion(down, now);
        else if (pending)
        {
            /* 一帧异常只等待复核。保持已有使能，不启动新动作，不延长已有动作时限。 */
            if (Group_State == GROUP_FORWARD || Group_State == GROUP_FAULT_REVERSE)
                update_motion(0U, now);
            else if ((Group_State == GROUP_FAULT_STOPPING || Group_State == GROUP_FAULT_REARM) &&
                     now - recovery_start >= RECOVERY_PREPARE_MS)
                selector_fault(GROUP_RECOVERY_TIMEOUT);
        }
        else if (Group_State != GROUP_STARTING && Group_State != GROUP_LOCKED &&
                 Group_State != GROUP_SELECTOR_FAULT)
            selector_fault(position == TONE_POSITION_FAULT ? GROUP_POSITION_LIMIT : GROUP_DM5_FAULT);
    }

    uint8_t enable = (valid || pending) && Group_WheelsRunning && selector_requested();
    DM_Guard_Request(&selector, now, enable);
    if (!enable || selector.state != DM_RUNNING)
        selector_tx.pending = 0U;
    else if (Tone_Selector_Fresh(now) && motion_tx_failed(Tone_Selector_Send(), &selector_tx, now))
    {
        selector_fault(GROUP_TX_FAULT);
        DM_Guard_Request(&selector, now, 0U);
    }
    Group_DM5State = (uint8_t)selector.state;
}
#endif

/* 上拨边沿（每次之间须回中）按四步循环：
 * 1. 拉高继电器，回中后仍继续检查两台 3508 在线；
 * 2. 在线确认后启动摩擦轮；3. 再次上拨后将速度目标在约 1 秒内降为 0；
 * 4. 再次上拨请求断电，待反馈确认摩擦轮停稳后拉低继电器。
 * 其他拨杆行为（包括拨弹盘的下拨控制）仍走原有逻辑。 */
void Remote_Group_Step(uint8_t sw, uint8_t raw_sw, uint32_t now)
{
    /* Refresh 先更新两台电机反馈的有效状态；在线检查使用本周期刷新后的结果。 */
    /* Refresh 发现失联会立即退出运行或制动，故先保存本周期的活动状态。 */
    uint8_t was_active = Group_WheelsRunning || Friction_Wheel_Braking();
    wheel_fault_t fault = Friction_Wheel_Refresh(now);
    uint8_t bus_ok = Can_Bus_Healthy(CAN1_PORT);
    if (!sw || !Group_WheelsRunning || raw_sw == SWITCH_DOWN)
        stop_armed = 0U;
    else if (raw_sw == SWITCH_MIDDLE)
        stop_armed = 1U;

    uint8_t up = sw == SWITCH_UP && raw_sw == SWITCH_UP &&
                 (previous_switch == SWITCH_MIDDLE ||
                  (stop_armed && DBus_New_Confirmation()));
#if REMOTE_DM5_INSTALLED
    uint8_t dm_ok = DM_Guard_Refresh(&selector, now, bus_ok);
    uint8_t check_target = selector.state == DM_RUNNING &&
        (Group_State == GROUP_FORWARD || Group_State == GROUP_FAULT_REVERSE || Group_State == GROUP_READY);
    tone_position_t position = Tone_Selector_Poll(now, sw && Group_WheelsRunning && dm_ok &&
                                                 fault == WHEEL_OK, check_target);
    dm_ok = dm_ok && position == TONE_POSITION_VALID;
    /* Evaluate this cycle's feedback before qualifying the first DOWN frame. */
    if (Group_State == GROUP_STARTING && dm_ok && fault == WHEEL_OK &&
        Friction_Wheel_Ready() && selector.state == DM_STOP_CONFIRMED)
        Group_State = GROUP_READY;
    /* 首个原始下档帧就应具备许可，禁止保持下档等待条件自动补齐。 */
    if (!sw || raw_sw != SWITCH_DOWN || !dm_ok || !Friction_Wheel_Ready())
        down_allowed = 0U;
    else if (previous_raw != SWITCH_DOWN)
        down_allowed = previous_switch == SWITCH_MIDDLE &&
                       (Group_State == GROUP_READY || Group_State == GROUP_SELECTOR_FAULT) &&
                       (selector.state == DM_STOP_CONFIRMED || selector.state == DM_RUNNING);
    uint8_t down = down_allowed && previous_switch == SWITCH_MIDDLE && sw == SWITCH_DOWN;
    previous_raw = sw ? raw_sw : 0U;
#endif
    previous_switch = sw;
    if (up) stop_armed = 0U;

    brush_result_t result = BRUSH_NONE;
    uint8_t start_request = up;
    uint8_t first_power_on = 0U;
    uint8_t first_power_off = 0U;
    uint8_t startup_result_ready = 0U;
    uint8_t power_off_result_ready = 0U;
    if (!sw)
    {
        /* 遥控掉线时清除所有等待/锁定状态，并按原有失联保护关闭继电器。 */
        startup_pending = startup_blocked = startup_verified = 0U;
        wheels_started_once = startup_log_pending = 0U;
        power_off_pending = power_off_log_pending = 0U;
        if (Brush_RelayOn) brush_power(0U);
        if (was_active) stop_group(GROUP_REMOTE_LOST);
    }
    else if (power_off_pending)
    {
        start_request = 0U;
        result = BRUSH_NOT_STOPPED;
        if (Friction_Wheel_Stopped())
        {
            brush_power(0U);
            startup_verified = wheels_started_once = 0U;
            power_off_pending = 0U;
            first_power_off = 1U;
            power_off_result_ready = 1U;
            result = BRUSH_POWER_OFF;
        }
    }
    else
    {
        if (sw == SWITCH_MIDDLE && raw_sw == SWITCH_MIDDLE)
        {
            /* 回中只解锁失败后的重试，上电检查继续，但不缓存提前上拨。 */
            startup_blocked = 0U;
        }

        if (up && !Brush_RelayOn)
        {
            /* 第一次上拨只给继电器上电并启动等待计时，不立即给摩擦轮发启动目标。 */
            brush_power(1U);
            brush_power_tick = now;
            startup_pending = 1U;
            startup_blocked = startup_verified = 0U;
            startup_command_tick = now;
            startup_log_pending = 1U;
            first_power_on = 1U;
            start_request = 0U;
            result = BRUSH_POWER_ON;
        }
        else if (up && startup_verified && wheels_started_once && !Group_WheelsRunning)
        {
            start_request = 0U;
            power_off_pending = 1U;
            power_off_command_tick = now;
            power_off_log_pending = 1U;
            result = BRUSH_NOT_STOPPED;
            if (Friction_Wheel_Stopped())
            {
                brush_power(0U);
                startup_verified = wheels_started_once = 0U;
                power_off_pending = 0U;
                first_power_off = 1U;
                power_off_result_ready = 1U;
                result = BRUSH_POWER_OFF;
            }
        }
        else if (up && !startup_verified && !startup_blocked && !startup_pending)
        {
            /* 继电器仍然上电但还没有通过检查时，新上拨重新检查。 */
            startup_pending = 1U;
            brush_power_tick = now;
            startup_command_tick = now;
            startup_log_pending = 1U;
            start_request = 0U;
        }

        if (startup_pending)
        {
            start_request = 0U;
            uint32_t elapsed = now - brush_power_tick;
            if ((elapsed >= BRUSH_POWER_SETTLE_MS && bus_ok && Friction_Wheel_Online()) ||
                elapsed >= BRUSH_POWER_TIMEOUT_MS)
            {
                startup_pending = 0U;
                startup_result_ready = 1U;
                if (!bus_ok)
                {
                    /* CAN 总线异常时保留继电器电源，但禁止本次启动，回中后才可重试。 */
                    startup_blocked = 1U;
                    Group_WheelFault = WHEEL_OK;
                    stop_group(GROUP_BUS_FAULT);
                    result = BRUSH_BUS_FAULT;
                }
                else if (!Friction_Wheel_Online())
                {
                    /* 任一 3508 没有新鲜反馈即判失败；保持继电器高电平并锁住启动。 */
                    startup_blocked = 1U;
                    Group_WheelFault = WHEEL_NO_FEEDBACK;
                    stop_group(GROUP_WHEEL_FAULT);
                    result = BRUSH_FEEDBACK_LOST;
                }
                else
                {
                    /* 第一次上拨只完成上电检查；下一次有效上拨才启动摩擦轮。 */
                    startup_verified = 1U;
                    Group_WheelFault = WHEEL_OK;
                    stop_group(GROUP_NO_FAULT);
                    result = BRUSH_POWER_ON;
                }
            }
        }
        /* 检查失败后，即使拨杆一直保持上档，也不自动重复检查或启动。 */
        if (startup_blocked) start_request = 0U;
    }

    if (!sw || first_power_on || first_power_off || startup_pending || startup_blocked)
    {
        /* 失联/上电/等待/锁定阶段均不进入后面的摩擦轮启动/停止切换逻辑。 */
    }
    else if ((was_active || start_request) && !bus_ok)
    {
        result = BRUSH_BUS_FAULT;
        Group_WheelFault = WHEEL_OK;
        stop_group(GROUP_BUS_FAULT);
    }
    else if ((was_active || start_request) && fault != WHEEL_OK)
    {
        result = fault == WHEEL_NO_FEEDBACK ? BRUSH_FEEDBACK_LOST : BRUSH_PROTECTION;
        Group_WheelFault = (uint8_t)fault;
        /* 失联或启动超时后保持继电器供电，待新反馈确认停稳才接受下一次人工启动。 */
        if (!power_off_pending) wheels_started_once = 0U;
        stop_group(GROUP_WHEEL_FAULT);
    }
    else if (start_request && Group_WheelsRunning)
    {
        result = BRUSH_STOP;
        stop_group(GROUP_NO_FAULT);
    }
    else if (start_request)
    {
        if (!Friction_Wheel_Stopped())
            result = BRUSH_NOT_STOPPED;
        else
        {
            if (Group_Failures >= FAILURE_LIMIT) Group_Failures = 0U;
            Group_WheelFault = WHEEL_OK;
            Group_Fault = GROUP_NO_FAULT;
            Friction_Wheel_Start(now);
            Group_WheelsRunning = 1U;
            Group_State = GROUP_STARTING;
            wheels_started_once = 1U;
            result = BRUSH_START;
        }
    }
#if !REMOTE_DM5_INSTALLED
    else if (Group_WheelsRunning && Friction_Wheel_Ready())
        Group_State = GROUP_WHEELS_ONLY_READY;
#endif

    /* 手动停机走原减速曲线，故障停机从当前周期起持续请求全零。 */
    can_status_t sent = Friction_Wheel_Control(Group_WheelsRunning, now);
    if (!Group_WheelsRunning) wheel_tx.pending = 0U;
    if (Group_WheelsRunning ? motion_tx_failed(sent, &wheel_tx, now) :
        (sent != CAN_OK && (result == BRUSH_STOP || was_active) && Group_Fault == GROUP_NO_FAULT))
    {
        result = BRUSH_SEND_FAILED;
        Group_WheelFault = WHEEL_SEND_FAILED;
        stop_group(GROUP_TX_FAULT);
        Friction_Wheel_Control(0U, now);
    }
    Group_WheelsStopped = Friction_Wheel_Stopped();
#if REMOTE_DM5_INSTALLED
    selector_step(down, position, now);
#endif
    if (up)
    {
        Brush_Command.tick = now;
        Brush_Command.result = result;
        Brush_Command.can_flags = Can_Bus_Diagnostics[CAN1_PORT].fault_flags;
        Brush_Command.wheel_fault = Group_WheelFault;
        Brush_Command.edges++;
    }
    if (startup_result_ready && startup_log_pending)
    {
        /* 将延迟得到的在线检查/启动结果写回触发这次等待的上拨记录。 */
        Brush_Command.tick = startup_command_tick;
        Brush_Command.result = result;
        Brush_Command.can_flags = Can_Bus_Diagnostics[CAN1_PORT].fault_flags;
        Brush_Command.wheel_fault = Group_WheelFault;
        startup_log_pending = 0U;
    }
    if (power_off_result_ready && power_off_log_pending)
    {
        Brush_Command.tick = power_off_command_tick;
        Brush_Command.result = result;
        Brush_Command.can_flags = Can_Bus_Diagnostics[CAN1_PORT].fault_flags;
        Brush_Command.wheel_fault = Group_WheelFault;
        power_off_log_pending = 0U;
    }
}
