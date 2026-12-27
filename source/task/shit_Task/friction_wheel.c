#include "friction_wheel.h"
#include "motor_feedback.h"
#include <math.h>

/* C620 反馈为电机转子 RPM，摩擦轮输出轴使用 P19 减速比换算。 */
#define P19_RATIO               (3591.0f / 187.0f) /* 3508 输出轴到转子的减速比约为 19.203 */
#define TARGET_ROTOR_RPM        (80.0f * P19_RATIO) /* 输出轴目标速度：80 RPM，对应的转子目标速度 */
#define READY_ERROR_ROTOR_RPM   (1.0f * P19_RATIO) /* 达速误差允许范围：输出轴 ±1 RPM */
#define RUN_ERROR_ROTOR_RPM     (6.0f * P19_RATIO) /* 正常运行跟踪误差上限：输出轴 ±6 RPM */
#define MAX_ROTOR_RPM           (100.0f * P19_RATIO) /* Cut drive on the first sample. */
#define SPIKE_CEILING_RPM       (101.0f * P19_RATIO)
#define SPIKE_CONFIRM_MS        3U
#define MILD_ERROR_RPM          (10.0f * P19_RATIO)
#define MILD_RECOVERY_MS        600U
/* 双轮独立运行不需要 5 号动作所需的精确同步。PI 目标、超速和电流限制不变。 */
#define RAMP_MS                 400U /* 毛刷模式下，目标速度从 0 平滑爬升到设定值的时间 */
/* 保留毛刷的启动与跟踪容差。送料另查两侧当前连续达速帧数。 */
#define START_ERROR_ROTOR_RPM   RUN_ERROR_ROTOR_RPM /* 毛刷模式启动容差放宽为输出轴 ±6 RPM */
#define BRUSH_START_MAX_MS      2000U /* 毛刷启动状态允许持续的最长时间 */
#define BRUSH_DIP_MS             400U /* 摩擦轮短时负载跌速后允许恢复跟踪的时间 */
#define BRUSH_MIN_PROGRESS_RPM  (0.5f * TARGET_ROTOR_RPM) /* 判断是否已达到半速进度的转速阈值 */
#define STARTUP_SAMPLE_MS       100U /* 启动日志的采样记录周期 */
static uint32_t ramp_elapsed;
volatile wheel_bench_debug_t Wheel_Debug;
volatile wheel_startup_log_t Wheel_Startup;

/* PI 按转子 RPM 计算。电流均为 C620 原始计数。 */
#define SPEED_KP                5.0f /* 速度环比例系数：RPM 误差乘以该系数得到比例电流 */
#define SPEED_KI_PER_MS         0.02f /* 速度环积分系数，每 1 ms 累加的积分增量系数 */
#define COMMAND_LIMIT        1000.0f /* C620 正反向电流指令的常规最大绝对值 */
#define TEMP_DERATE_C            60U /* 电机温度开始降额的阈值 */
#define TEMP_TRIP_C              80U /* 电机温度达到该阈值时直接停车报热故障 */
#define CURRENT_DERATE          800.0f /* 电流开始降额的阈值，单位为 C620 原始反馈计数 */
#define CURRENT_TRIP           1500.0f /* 绝对电流达到该阈值时直接停车报过流故障 */
/* 仅在 2 号起步时放宽正向限幅，保留原有速度斜坡和 PI。 */
#define M2_START_LIMIT         1250.0f /* 2号摩擦轮启动助力允许的正向指令上限 */
#define M2_DERATE_KNEE         1150.0f /* 2号启动电流降额区间的内端阈值 */
#define M2_START_WINDOW_MS      400U /* 2号启动助力最多允许使用的时间窗口 */
#define M2_EXIT_ROTOR_RPM      (1.0f * P19_RATIO) /* 反馈达到约 1 输出轴 RPM 后退出启动助力逻辑 */
#define M2_MAX_FEEDBACK_AGE_MS    5U /* 启动助力允许使用的最大反馈滞后时间 */
#define START_TIMEOUT_MS       1500U /* 启动阶段在仍未达到要求速度时的超时判定时间 */
#define READY_FRAMES              3U /* 达速或停稳确认所需连续有效反馈帧数 */
#define STALL_ROTOR_RPM           2.0f /* 判定电机是否移动的低速阈值，单位为转子 RPM */
#define STALL_LOAD              120.0f /* 低电流状态判定或堵转辅助判断使用的电流阈值 */
#define STOP_SPIKE_LIMIT        (2.0f * STALL_LOAD) /* 停止后允许的低电流尖峰上限，超过则撤销停稳 */
#define STALL_TIME_MS           400U /* 满足堵转条件后触发堵转故障的持续时间 */
#define RUN_ERROR_TIME_MS       200U /* 正常运行中速度误差超限后触发故障的持续时间 */

typedef struct
{
    motor_feedback_t feedback;
    float integral, limit;
    int16_t output;
    uint32_t last_moving, last_tracking;
    uint8_t ready_frames, stopped_frames, idle_high_history;
    uint8_t started;
} wheel_t;

static wheel_t wheels[2];
static uint8_t running, zero_sent;
static uint8_t m2_start_allowed;
static uint8_t m2_motion_frames;
static uint32_t start_tick, last_control;
static uint8_t spike_pending[2];
static uint32_t spike_tick[2];

/* 记录与本次反馈对应的上一周期指令。错过采样点时不补造历史数据。 */
static void record_startup(uint32_t elapsed)
{
    uint32_t n = Wheel_Startup.count;
    if (elapsed > START_TIMEOUT_MS || n >= WHEEL_STARTUP_SAMPLES) return;
    if (n && elapsed / STARTUP_SAMPLE_MS ==
             Wheel_Startup.samples[n - 1U].elapsed_ms / STARTUP_SAMPLE_MS) return;

    volatile wheel_startup_sample_t *s = &Wheel_Startup.samples[n];
    s->elapsed_ms = (uint16_t)elapsed;
    s->valid_mask = 0U;
    for (uint8_t i = 0; i < 2; ++i)
    {
        if (wheels[i].feedback.valid) s->valid_mask |= (1U << i);
        s->rotor_rpm[i] = (int16_t)DJI_Motors.motor_msg[i].motor_speed;
        s->current[i] = (int16_t)DJI_Motors.motor_msg[i].torque_current;
        s->command[i] = wheels[i].output;
    }
    Wheel_Startup.count = n + 1U;
}

void Friction_Wheel_Init(void)
{
    spike_pending[0] = spike_pending[1] = 0U;
    wheels[0] = wheels[1] = (wheel_t){0};
    running = zero_sent = m2_start_allowed = 0U;
    Wheel_Startup.count = Wheel_Startup.sequence = 0U;
    ramp_elapsed = 0U;
    Wheel_Debug = (wheel_bench_debug_t){0};
}

void Friction_Wheel_Start(uint32_t now)
{
    ramp_elapsed = 0U;
    Wheel_Debug = (wheel_bench_debug_t){0};
    running = 1U;
    m2_start_allowed = 1U;
    m2_motion_frames = 0U;
    zero_sent = 0U;
    start_tick = now;
    last_control = now - 1U;
    for (uint8_t i = 0; i < 2; ++i)
    {
        wheel_t *w = &wheels[i];
        w->last_moving = w->last_tracking = now;
        w->integral = 0.0f;
        w->ready_frames = w->stopped_frames = 0U;
        w->idle_high_history = 0U;
        w->started = 0U;
    }
    Wheel_Startup.count = 0U;
    Wheel_Startup.sequence++;
    record_startup(0U);
}

uint8_t Friction_Wheel_Ready(void)
{
    return running && wheels[0].started && wheels[1].started &&
           wheels[0].ready_frames >= READY_FRAMES && wheels[1].ready_frames >= READY_FRAMES;
}

/* DJI 没有失能状态位，仅确认已发零电流且两轮反馈低速、低电流。 */
uint8_t Friction_Wheel_Stopped(void)
{
    return !running && zero_sent && wheels[0].feedback.valid && wheels[1].feedback.valid &&
           wheels[0].stopped_frames >= READY_FRAMES && wheels[1].stopped_frames >= READY_FRAMES;
}

static void reset_stopped(wheel_t *w)
{
    w->stopped_frames = w->idle_high_history = 0U;
}

/* 初次停稳仍须连续三帧低速、低电流。之后仅对新反馈做三点中值判定：
 * 允许单个小尖峰，三帧内两次超阈值或一次达到硬上限立即撤销停稳。
 * 速度、过流、降额及运行时的堵转判断始终使用原始反馈。 */
static void update_stopped(wheel_t *w, uint8_t updated, float rpm, float current)
{
    if (!zero_sent || fabsf(rpm) > STALL_ROTOR_RPM || current >= STOP_SPIKE_LIMIT)
    {
        reset_stopped(w);
        return;
    }
    if (!updated) return;
    uint8_t high = current >= STALL_LOAD;
    if (high && (w->stopped_frames < READY_FRAMES || w->idle_high_history != 0U))
    {
        reset_stopped(w);
        return;
    }
    w->idle_high_history = ((w->idle_high_history << 1) | high) & 3U;
    if (w->stopped_frames < READY_FRAMES) w->stopped_frames++;
}

static wheel_fault_t check_wheel(uint8_t i, uint8_t updated, uint32_t now)
{
    wheel_t *w = &wheels[i];
    const can_motor_t *m = &DJI_Motors.motor_msg[i];
    float rpm = m->motor_speed;
    float current = fabsf(m->torque_current);
    float error = fabsf(TARGET_ROTOR_RPM - rpm);
    uint8_t temp = (uint8_t)m->temp;

    if (!w->feedback.valid) return WHEEL_NO_FEEDBACK;
    if (temp >= TEMP_TRIP_C) return WHEEL_HOT;
    if (current >= CURRENT_TRIP) return WHEEL_OVERCURRENT;
    /* Only a small positive overshoot gets one fresh sample for confirmation.
     * No drive or feed permission while waiting. Never extend on stale feedback. */
    if (!running) spike_pending[i] = 0U;
    if (spike_pending[i])
    {
        if (now - spike_tick[i] >= SPIKE_CONFIRM_MS ||
            (updated && fabsf(rpm) > MAX_ROTOR_RPM))
            return WHEEL_OVERSPEED;
        if (updated) spike_pending[i] = 0U;
    }
    if (fabsf(rpm) > MAX_ROTOR_RPM)
    {
        if (!running || rpm < 0.0f || rpm > SPIKE_CEILING_RPM)
            return WHEEL_OVERSPEED;
        if (!spike_pending[i])
        {
            spike_tick[i] = now;
            spike_pending[i] = 1U;
        }
    }

    float thermal = temp <= TEMP_DERATE_C ? 1.0f :
                    (float)(TEMP_TRIP_C - temp) / (TEMP_TRIP_C - TEMP_DERATE_C);
    float load = current <= CURRENT_DERATE ? 1.0f :
                 (CURRENT_TRIP - current) / (CURRENT_TRIP - CURRENT_DERATE);
    w->limit = COMMAND_LIMIT * (thermal < load ? thermal : load);

    if (!running)
    {
        update_stopped(w, updated, rpm, current);
        return WHEEL_OK;
    }
    /* 仅用新反馈确认 2 号已起转。单帧轻微抖动只抑制当帧助力。
     * 明显运动、反向运动、已连续起转，均不再允许本次助力。 */
    if (i == 1U && updated && m2_start_allowed)
    {
        if (rpm <= -M2_EXIT_ROTOR_RPM || rpm >= 2.0f * M2_EXIT_ROTOR_RPM)
            m2_start_allowed = 0U;
        else if (rpm < M2_EXIT_ROTOR_RPM)
            m2_motion_frames = 0U;
        else if (++m2_motion_frames >= READY_FRAMES)
            m2_start_allowed = 0U;
    }
    if (error > START_ERROR_ROTOR_RPM)
        w->ready_frames = 0U;
    else if (updated && w->ready_frames < READY_FRAMES)
        w->ready_frames++;

    if (fabsf(rpm) > STALL_ROTOR_RPM ||
        (current < STALL_LOAD && fabsf((float)w->output) < STALL_LOAD))
        w->last_moving = now;
    else if (now - w->last_moving >= STALL_TIME_MS)
        return WHEEL_STALL;

    /* 1.5 s 时已正向达到半速才允许再加速最多 500 ms。
     * 失联、堵转及电流等故障在上方独立检查，无法通过本分支延期。 */
    if (!w->started)
    {
        uint32_t elapsed = now - start_tick;
        if (w->ready_frames >= READY_FRAMES && elapsed <= BRUSH_START_MAX_MS)
            w->started = 1U;
        else if (elapsed >= BRUSH_START_MAX_MS ||
                 (elapsed >= START_TIMEOUT_MS && rpm < BRUSH_MIN_PROGRESS_RPM))
            return WHEEL_START_TIMEOUT;
    }
    /* 短时接触负载允许恢复。跌到半速以下仍按原时限停机。 */
    uint32_t tracking_ms = rpm >= BRUSH_MIN_PROGRESS_RPM ? BRUSH_DIP_MS : RUN_ERROR_TIME_MS;
    if (error <= MILD_ERROR_RPM) tracking_ms = MILD_RECOVERY_MS;
    if (!w->started || error <= RUN_ERROR_ROTOR_RPM)
        w->last_tracking = now;
    else if (now - w->last_tracking >= tracking_ms)
        return WHEEL_SPEED_ERROR;
    return WHEEL_OK;
}

wheel_fault_t Friction_Wheel_Refresh(uint32_t now)
{
    uint8_t updated[2];
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0; i < 2; ++i)
    {
        const can_msg_t *msg = &DJI_Motors.motor_msg[i].can_msg;
        updated[i] = (msg->cnt != wheels[i].feedback.count);
        Motor_Feedback_Update(&wheels[i].feedback, msg, now);
    }
    Motor_DJI_Refresh(&DJI_Motors);
    __set_PRIMASK(mask);

    if (running) record_startup(now - start_tick);
    wheel_fault_t first = check_wheel(0U, updated[0], now);
    wheel_fault_t second = check_wheel(1U, updated[1], now);
    for (uint8_t i = 0; i < 2; ++i)
    {
        float rpm = DJI_Motors.motor_msg[i].motor_speed / P19_RATIO;
        Wheel_Debug.output_rpm[i] = rpm;
        if (running && wheels[i].feedback.valid && fabsf(rpm) > Wheel_Debug.peak_abs_output_rpm[i])
            Wheel_Debug.peak_abs_output_rpm[i] = fabsf(rpm);
    }
    if (first != WHEEL_OK || second != WHEEL_OK)
    {
        if (running)
        {
            Wheel_Debug.fault_after_ms = now - start_tick;
            for (uint8_t i = 0; i < 2; ++i)
            {
                Wheel_Debug.fault_rotor_rpm[i] = (int16_t)DJI_Motors.motor_msg[i].motor_speed;
                Wheel_Debug.fault_current[i] = (int16_t)DJI_Motors.motor_msg[i].torque_current;
                Wheel_Debug.fault_command[i] = wheels[i].output;
                Wheel_Debug.fault_code[i] = (uint8_t)(i == 0 ? first : second);
            }
        }
        reset_stopped(&wheels[0]);
        reset_stopped(&wheels[1]);
        return first != WHEEL_OK ? first : second;
    }
    return WHEEL_OK;
}

static float clamp_output(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

/* 一次人工启动只允许一次助力。已转起来、过热或反馈滞后均退出，
 * 即使之后再次卡住也不重复助力。正常限幅继续用于积分和制动。 */
static float m2_forward_limit(uint32_t now)
{
    const wheel_t *w = &wheels[1];
    const can_motor_t *m = &DJI_Motors.motor_msg[1];
    if (!m2_start_allowed) return w->limit;
    float current = fabsf(m->torque_current);
    if (now - start_tick >= M2_START_WINDOW_MS ||
        !w->feedback.valid || now - w->feedback.last_tick >= M2_MAX_FEEDBACK_AGE_MS ||
        current >= M2_START_LIMIT ||
        (uint8_t)m->temp >= TEMP_DERATE_C)
    {
        m2_start_allowed = 0U;
        return w->limit;
    }

    if (fabsf(m->motor_speed) >= M2_EXIT_ROTOR_RPM)
    {
        return w->limit;
    }

    /* 反馈绝对值从 800 起降额，1150 时回到 1000，1250 时完全退出助力。
     * 过流和堵转仍由 check_wheel 在计算输出前直接判定。 */
    if (current <= CURRENT_DERATE) return M2_START_LIMIT;
    if (current < M2_DERATE_KNEE)
        return M2_START_LIMIT - (M2_START_LIMIT - COMMAND_LIMIT) *
               (current - CURRENT_DERATE) / (M2_DERATE_KNEE - CURRENT_DERATE);
    float remaining = (M2_START_LIMIT - current) / (M2_START_LIMIT - M2_DERATE_KNEE);
    return w->limit + (COMMAND_LIMIT - w->limit) * remaining;
}

static int16_t wheel_pi(wheel_t *w, float rpm, float reference, uint32_t dt, float forward_limit)
{
    float error = reference - rpm;
    float p = SPEED_KP * error;
    /* 降额时先收紧积分上限。饱和后只允许能让输出退出饱和的积分方向。 */
    w->integral = clamp_output(w->integral, w->limit);
    float next = w->integral + SPEED_KI_PER_MS * error * dt;
    if (!((p + next > w->limit && error > 0.0f) || (p + next < -w->limit && error < 0.0f)))
        w->integral = clamp_output(next, w->limit);
    /* 超过目标 1 输出轴 RPM 后，消除仍在正向驱动的积分余量。 */
    if (rpm > TARGET_ROTOR_RPM + READY_ERROR_ROTOR_RPM && w->integral > SPEED_KP * READY_ERROR_ROTOR_RPM)
        w->integral = SPEED_KP * READY_ERROR_ROTOR_RPM;
    float command = p + w->integral;
    if (command > forward_limit) command = forward_limit;
    if (command < -w->limit) command = -w->limit;
    return (int16_t)command;
}

can_status_t Friction_Wheel_Control(uint8_t run, uint32_t now)
{
    uint32_t dt = now - last_control;
    if (dt > 10U) dt = 10U;
    last_control = now;
    if (!run) running = m2_start_allowed = 0U;

    float reference = TARGET_ROTOR_RPM;
    /* 启动时用平滑斜坡，停止路径不经过斜坡。两轮共用速度目标，各自闭环。 */
    ramp_elapsed = running ? ramp_elapsed + dt : 0U;
    if (ramp_elapsed > RAMP_MS) ramp_elapsed = RAMP_MS;
    float x = (float)ramp_elapsed / RAMP_MS;
    reference *= x * x * (3.0f - 2.0f * x);
    Wheel_Debug.reference_output_rpm = reference / P19_RATIO;

    for (uint8_t i = 0; i < 2; ++i)
    {
        wheel_t *w = &wheels[i];
        if (running && !spike_pending[0] && !spike_pending[1])
        {
            float forward_limit = i == 1U ? m2_forward_limit(now) : w->limit;
            w->output = wheel_pi(w, DJI_Motors.motor_msg[i].motor_speed, reference, dt, forward_limit);
        }
        else
        {
            w->integral = 0.0f;
            w->output = 0;
        }
    }
    can_status_t status = set_motor_parameter(&DJI_Motors, wheels[0].output, wheels[1].output, 0, 0);
    zero_sent = !running && status == CAN_OK;
    return status;
}
