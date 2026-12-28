#include "friction_wheel.h"
#include "motor_feedback.h"
#include <math.h>

/* C620 反馈为电机转子 RPM，摩擦轮输出轴使用 P19 减速比换算。 */
#define P19_RATIO               (3591.0f / 187.0f) /* 3508 输出轴到转子的减速比约为 19.203 */
#define MOTOR_1_DIRECTION       (-1.0f) /* 1号3508（反馈ID 0x201）安装方向反向 */
#define TARGET_ROTOR_RPM        (400.0f * P19_RATIO) /* 输出轴目标速度：200 RPM，对应的转子目标速度 */
#define PI_BLEED_ROTOR_RPM      (1.0f * P19_RATIO)
#define READY_MIN_ROTOR_RPM     (100.0f * P19_RATIO) /* Strict output-shaft threshold. */
#define MAX_ROTOR_RPM           (600.0f * P19_RATIO) /* Cut drive on the first sample. */
#define SPIKE_CEILING_RPM       (MAX_ROTOR_RPM + P19_RATIO)
#define SPIKE_CONFIRM_MS        3U
#define RAMP_MS                 800U /* 毛刷模式下，目标速度从 0 平滑爬升到设定值的时间 */
#define STOP_RAMP_MS           1000U /* 停机时将当前转速目标平滑降到 0 的时间 */
#define BRUSH_START_MAX_MS      3000U /* 毛刷启动状态允许持续的最长时间 */
#define BRUSH_DIP_MS             1000U /* 摩擦轮短时负载跌速后允许恢复跟踪的时间 */
#define BRUSH_MIN_PROGRESS_RPM  (80.0f * P19_RATIO) /* Keep the original dip threshold below 50 RPM. */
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
#define CURRENT_TRIP           2500.0f /* 绝对电流达到该阈值时直接停车报过流故障 */
/* 仅在 2 号起步时放宽正向限幅，保留原有速度斜坡和 PI。 */
#define M2_START_LIMIT         1250.0f /* 2号摩擦轮启动助力允许的正向指令上限 */
#define M2_DERATE_KNEE         1150.0f /* 2号启动电流降额区间的内端阈值 */
#define M2_START_WINDOW_MS      800U /* 2号启动助力最多允许使用的时间窗口 */
#define M2_EXIT_ROTOR_RPM      (1.0f * P19_RATIO) /* 反馈达到约 1 输出轴 RPM 后退出启动助力逻辑 */
#define M2_MAX_FEEDBACK_AGE_MS    5U /* 启动助力允许使用的最大反馈滞后时间 */
#define START_TIMEOUT_MS       1500U /* 启动阶段在仍未达到要求速度时的超时判定时间 */
#define READY_FRAMES              3U /* Stop and M2 assist confirmation only. */
#define STOP_ROTOR_RPM           2.0f /* 判定电机是否移动的低速阈值，单位为转子 RPM */
#define STOP_LOAD               120.0f /* Idle current threshold for stop confirmation. */
#define STOP_SPIKE_LIMIT        (2.0f * STOP_LOAD) /* 停止后允许的低电流尖峰上限，超过则撤销停稳 */
#define RUN_ERROR_TIME_MS       200U /* 正常运行中速度误差超限后触发故障的持续时间 */

typedef struct
{
    motor_feedback_t feedback;
    float integral, limit;
    int16_t output;
    uint32_t reserved, last_tracking; /* Keep the Ozone wheel record layout. */
    uint8_t ready, stopped_frames, idle_high_history;
    uint8_t started;
} wheel_t;

static wheel_t wheels[2];
static uint8_t running, braking, zero_sent;
static uint8_t m2_start_allowed;
static uint8_t m2_motion_frames;
static uint32_t start_tick, stop_tick, last_control;
static uint8_t spike_pending[2];
static float stop_start_rpm[2];

static inline float wheel_feedback_rpm(uint8_t i)
{
    float rpm = DJI_Motors.motor_msg[i].motor_speed;
    return i == 0U ? MOTOR_1_DIRECTION * rpm : rpm;
}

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
        s->rotor_rpm[i] = (int16_t)wheel_feedback_rpm(i);
        s->current[i] = (int16_t)DJI_Motors.motor_msg[i].torque_current;
        s->command[i] = i == 0U ? (int16_t)(-wheels[i].output) : wheels[i].output;
    }
    Wheel_Startup.count = n + 1U;
}

void Friction_Wheel_Init(void)
{
    spike_pending[0] = spike_pending[1] = 0U;
    wheels[0] = wheels[1] = (wheel_t){0};
    running = braking = zero_sent = m2_start_allowed = 0U;
    Wheel_Startup.count = Wheel_Startup.sequence = 0U;
    ramp_elapsed = stop_tick = 0U;
    stop_start_rpm[0] = stop_start_rpm[1] = 0.0f;
    Wheel_Debug = (wheel_bench_debug_t){0};
}

void Friction_Wheel_Start(uint32_t now)
{
    ramp_elapsed = 0U;
    Wheel_Debug = (wheel_bench_debug_t){0};
    running = 1U;
    braking = 0U;
    m2_start_allowed = 1U;
    m2_motion_frames = 0U;
    zero_sent = 0U;
    start_tick = now;
    last_control = now - 1U;
    for (uint8_t i = 0; i < 2; ++i)
    {
        wheel_t *w = &wheels[i];
        w->last_tracking = now;
        w->integral = 0.0f;
        w->ready = w->stopped_frames = 0U;
        w->idle_high_history = 0U;
        w->started = 0U;
    }
    Wheel_Startup.count = 0U;
    Wheel_Startup.sequence++;
    record_startup(0U);
}

uint8_t Friction_Wheel_Ready(void)
{
    return running && !braking && wheels[0].started && wheels[1].started &&
           wheels[0].feedback.valid && wheels[1].feedback.valid &&
           wheels[0].ready && wheels[1].ready;
}

uint8_t Friction_Wheel_Braking(void)
{
    return braking;
}

uint8_t Friction_Wheel_Online(void)
{
    /* Refresh 每周期更新 valid；它表示两台电机都在反馈超时窗口内收到有效帧，
     * 不表示电机已达到启动转速。启动转速仍由 Friction_Wheel_Ready 单独判断。 */
    return wheels[0].feedback.valid && wheels[1].feedback.valid;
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
    if (!zero_sent || fabsf(rpm) > STOP_ROTOR_RPM || current >= STOP_SPIKE_LIMIT)
    {
        reset_stopped(w);
        return;
    }
    if (!updated) return;
    uint8_t high = current >= STOP_LOAD;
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
    float rpm = wheel_feedback_rpm(i);
    float current = fabsf(m->torque_current);
    w->ready = 0U;
    w->limit = COMMAND_LIMIT;
    /* Only a small positive overshoot gets one fresh sample for confirmation.
     * No drive or feed permission while waiting. Never extend on stale feedback. */
    if (!running) spike_pending[i] = 0U;

    if (braking)
    {
        return w->feedback.valid ? WHEEL_OK : WHEEL_NO_FEEDBACK;
    }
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
    /* wheel_feedback_rpm already accounts for the reversed mounting of motor 1. */
    w->ready = rpm > READY_MIN_ROTOR_RPM && !spike_pending[i];

    /* Keep the independent startup deadline and running speed checks. */
    if (!w->started)
    {
        uint32_t elapsed = now - start_tick;
        if (w->ready && elapsed <= BRUSH_START_MAX_MS)
            w->started = 1U;
    }
    /* 短时接触负载允许恢复。跌到40 RPM以下仍按原时限停机。 */
    w->last_tracking = now;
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

    if (running && !braking) record_startup(now - start_tick);
    wheel_fault_t first = check_wheel(0U, updated[0], now);
    wheel_fault_t second = check_wheel(1U, updated[1], now);
    for (uint8_t i = 0; i < 2; ++i)
    {
        float rpm = wheel_feedback_rpm(i) / P19_RATIO;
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
                Wheel_Debug.fault_rotor_rpm[i] = (int16_t)wheel_feedback_rpm(i);
                Wheel_Debug.fault_current[i] = (int16_t)DJI_Motors.motor_msg[i].torque_current;
                Wheel_Debug.fault_command[i] = i == 0U ? (int16_t)(-wheels[i].output) : wheels[i].output;
                Wheel_Debug.fault_code[i] = (uint8_t)(i == 0 ? first : second);
            }
        }
        reset_stopped(&wheels[0]);
        reset_stopped(&wheels[1]);
        return first != WHEEL_OK ? first : second;
    }
    return WHEEL_OK;
}

static float clamp_output(float value, float limit)//
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

/* 一次人工启动只允许一次助力。已转起来、过热或反馈滞后均退出，
 * 即使之后再次卡住也不重复助力。正常限幅继续用于积分和制动。 */
static float m2_forward_limit(uint32_t now)//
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
     * Current and temperature limits remain active in check_wheel. */
    if (current <= CURRENT_DERATE) return M2_START_LIMIT;
    if (current < M2_DERATE_KNEE)
        return M2_START_LIMIT - (M2_START_LIMIT - COMMAND_LIMIT) *
               (current - CURRENT_DERATE) / (M2_DERATE_KNEE - CURRENT_DERATE);
    float remaining = (M2_START_LIMIT - current) / (M2_START_LIMIT - M2_DERATE_KNEE);
    return w->limit + (COMMAND_LIMIT - w->limit) * remaining;
}

static int16_t wheel_pi(wheel_t *w, float rpm, float reference, uint32_t dt, float forward_limit)//
{
    float error = reference - rpm;
    float p = SPEED_KP * error;
    /* 降额时先收紧积分上限。饱和后只允许能让输出退出饱和的积分方向。 */
    w->integral = clamp_output(w->integral, w->limit);
    float next = w->integral + SPEED_KI_PER_MS * error * dt;
    if (!((p + next > w->limit && error > 0.0f) || (p + next < -w->limit && error < 0.0f)))
        w->integral = clamp_output(next, w->limit);
    /* 超过目标 1 输出轴 RPM 后，消除仍在正向驱动的积分余量。 */
    if (rpm > TARGET_ROTOR_RPM + PI_BLEED_ROTOR_RPM && w->integral > SPEED_KP * PI_BLEED_ROTOR_RPM)
        w->integral = SPEED_KP * PI_BLEED_ROTOR_RPM;
    float command = p + w->integral;
    if (command > forward_limit) command = forward_limit;
    if (command < -w->limit) command = -w->limit;
    return (int16_t)command;
}

can_status_t Friction_Wheel_Control(uint8_t run, uint32_t now)//
{
    uint32_t dt = now - last_control;
    if (dt > 10U) dt = 10U;
    last_control = now; 
    if (!run && running && !braking)
    {
        braking = 1U;
        m2_start_allowed = 0U;
        stop_tick = now;
        ramp_elapsed = 0U;
        for (uint8_t i = 0; i < 2; ++i)
        {
            stop_start_rpm[i] = wheel_feedback_rpm(i);
            wheels[i].integral = 0.0f;
        }
    }

    if (braking && (!wheels[0].feedback.valid || !wheels[1].feedback.valid))
    {
        /* 失去任一速度反馈时不再闭环制动，退回零电流并等待停稳反馈恢复。 */
        braking = 0U;
        running = 0U;
        wheels[0].integral = wheels[1].integral = 0.0f;
        wheels[0].output = wheels[1].output = 0;
    }

    if (braking)
    {
        uint32_t elapsed = now - stop_tick;
        float x = elapsed >= STOP_RAMP_MS ? 1.0f : (float)elapsed / STOP_RAMP_MS;
        float remaining = 1.0f - x * x * (3.0f - 2.0f * x);
        float reference_sum = 0.0f;
        uint8_t stopped = 1U;

        for (uint8_t i = 0; i < 2; ++i)
        {
            wheel_t *w = &wheels[i];
            float rpm = wheel_feedback_rpm(i);
            float reference = stop_start_rpm[i] * remaining;
            reference_sum += reference;
            if (fabsf(rpm) <= STOP_ROTOR_RPM)
            {
                w->integral = 0.0f;
                w->output = 0;
                continue;
            }

            int16_t command = wheel_pi(w, rpm, reference, dt, w->limit);
            /* 制动电流只允许与当前转动方向相反，避免减速时反而重新加速。 */
            if ((rpm > 0.0f && command > 0) || (rpm < 0.0f && command < 0))
            {
                command = 0;
                w->integral = 0.0f;
            }
            w->output = command;
            stopped = 0U;
        }

        Wheel_Debug.reference_output_rpm = 0.5f * reference_sum / P19_RATIO;
        if (stopped)
        {
            braking = 0U;
            running = 0U;
            wheels[0].integral = wheels[1].integral = 0.0f;
            wheels[0].output = wheels[1].output = 0;
        }
    }
    else if (running)
    {
        float reference = TARGET_ROTOR_RPM;
        /* 启动时两轮共用平滑速度斜坡；正常运行沿用原 PI 控制。 */
        ramp_elapsed += dt;
        if (ramp_elapsed > RAMP_MS) ramp_elapsed = RAMP_MS;
        float x = (float)ramp_elapsed / RAMP_MS;
        reference *= x * x * (3.0f - 2.0f * x);
        Wheel_Debug.reference_output_rpm = reference / P19_RATIO;

        for (uint8_t i = 0; i < 2; ++i)
        {
            wheel_t *w = &wheels[i];
            if (!spike_pending[0] && !spike_pending[1])
            {
                float forward_limit = i == 1U ? m2_forward_limit(now) : w->limit;
                w->output = wheel_pi(w, wheel_feedback_rpm(i), reference, dt, forward_limit);
            }
            else
            {
                w->integral = 0.0f;
                w->output = 0;
            }
        }
    }
    else
    {
        ramp_elapsed = 0U;
        Wheel_Debug.reference_output_rpm = 0.0f;
        wheels[0].integral = wheels[1].integral = 0.0f;
        wheels[0].output = wheels[1].output = 0;
    }

    int16_t motor_1_command = running ? (int16_t)(-wheels[0].output) : 0;
    can_status_t status = set_motor_parameter(&DJI_Motors, motor_1_command, wheels[1].output, 0, 0);
    zero_sent = !running && status == CAN_OK;
    return status;
}
