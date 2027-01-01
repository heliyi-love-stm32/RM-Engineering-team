#include "friction_wheel.h"
#include "motor_feedback.h"
#include <math.h>

/* C620 反馈为电机转子 RPM，摩擦轮输出轴使用 P19 减速比换算。 */
#define P19_RATIO               (3591.0f / 187.0f) /* 3508 输出轴到转子的减速比约为 19.203 */
#define MOTOR_1_DIRECTION       (-1.0f) /* 1号3508（反馈ID 0x201）安装方向反向 */
#define TARGET_ROTOR_RPM        (400.0f * P19_RATIO) /* 输出轴目标速度：400 RPM，对应的转子目标速度 */
#define PI_BLEED_ROTOR_RPM      (1.0f * P19_RATIO)
#define READY_MIN_ROTOR_RPM     (50.0f * P19_RATIO) /* 两轮分别按安装方向换算，均须严格超过 50 RPM。 */
#define RAMP_MS                 800U /* 毛刷模式下，目标速度从 0 平滑爬升到设定值的时间 */
#define STOP_RAMP_MS           1000U /* 停机时将当前转速目标平滑降到 0 的时间 */
static uint32_t ramp_elapsed;
volatile wheel_bench_debug_t Wheel_Debug;
volatile wheel_startup_log_t Wheel_Startup;

/* PI 按转子 RPM 计算。电流均为 C620 原始计数。 */
#define SPEED_KP                5.0f /* 速度环比例系数：RPM 误差乘以该系数得到比例电流 */
#define SPEED_KI_PER_MS         0.02f /* 速度环积分系数，每 1 ms 累加的积分增量系数 */
#define COMMAND_LIMIT        1000.0f /* C620 正反向电流指令的常规最大绝对值 */
#define READY_FRAMES              3U /* 停稳确认所需的新反馈帧数 */
#define BRAKE_END_ROTOR_RPM      2.0f /* 保持原手动制动结束速度。 */
#define STOP_ROTOR_RPM           5.0f /* 判定电机是否移动的低速阈值，单位为转子 RPM */
#define STOP_LOAD               180.0f /* Idle current threshold for stop confirmation. */
#define STOP_SPIKE_LIMIT        (2.0f * STOP_LOAD) /* 停止后允许的低电流尖峰上限，超过则撤销停稳 */

typedef struct
{
    motor_feedback_t feedback;
    float integral, limit;
    int16_t output;
    uint32_t reserved, last_tracking; /* Keep the Ozone wheel record layout. */
    uint8_t ready, stopped_frames, idle_high_history;
} wheel_t;

static wheel_t wheels[2];
static uint8_t running, braking, zero_sent;
static uint32_t start_tick, stop_tick, last_control;
static uint8_t pair_started;
static float stop_start_rpm[2];

static inline float wheel_feedback_rpm(uint8_t i)
{
    if (!wheels[i].feedback.valid) return 0.0f;
    float rpm = DJI_Motors.motor_msg[i].motor_speed;
    return i == 0U ? MOTOR_1_DIRECTION * rpm : rpm;
}

/* 记录与本次反馈对应的上一周期指令。错过采样点时不补造历史数据。 */
static void record_startup(uint32_t elapsed)
{
    uint32_t n = Wheel_Startup.count;
    if (elapsed > BRUSH_START_MAX_MS || n >= WHEEL_STARTUP_SAMPLES) return;
    if (n && elapsed / STARTUP_SAMPLE_MS ==
             Wheel_Startup.samples[n - 1U].elapsed_ms / STARTUP_SAMPLE_MS) return;

    volatile wheel_startup_sample_t *s = &Wheel_Startup.samples[n];
    s->elapsed_ms = (uint16_t)elapsed;
    s->valid_mask = 0U;
    for (uint8_t i = 0; i < 2; ++i)
    {
        if (wheels[i].feedback.valid) s->valid_mask |= (1U << i);
        s->rotor_rpm[i] = (int16_t)wheel_feedback_rpm(i);
        s->current[i] = wheels[i].feedback.valid ? (int16_t)DJI_Motors.motor_msg[i].torque_current : 0;
        s->command[i] = i == 0U ? (int16_t)(-wheels[i].output) : wheels[i].output;
    }
    Wheel_Startup.count = n + 1U;
}

void Friction_Wheel_Init(void)
{
    pair_started = 0U;
    wheels[0] = wheels[1] = (wheel_t){0};
    running = braking = zero_sent = 0U;
    Wheel_Startup.count = Wheel_Startup.sequence = 0U;
    ramp_elapsed = stop_tick = 0U;
    stop_start_rpm[0] = stop_start_rpm[1] = 0.0f;
    Wheel_Debug = (wheel_bench_debug_t){0};
}

void Friction_Wheel_Start(uint32_t now)
{
    ramp_elapsed = 0U;
    Wheel_Debug = (wheel_bench_debug_t){0};
    Wheel_Debug.feedback_valid_mask = wheels[0].feedback.valid | (wheels[1].feedback.valid << 1);
    pair_started = 0U;
    running = 1U;
    braking = 0U;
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
    }
    Wheel_Startup.count = 0U;
    Wheel_Startup.sequence++;
    record_startup(0U);
}

uint8_t Friction_Wheel_Ready(void)
{
    return running && !braking && pair_started &&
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

/* 初次停稳须连续三帧低速、低电流。确认后仅允许一次小电流尖峰。 */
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

void Friction_Wheel_Abort(void)
{
    running = braking = pair_started = zero_sent = 0U;
    ramp_elapsed = 0U;
    Wheel_Debug.reference_output_rpm = 0.0f;
    for (uint8_t i = 0; i < 2; ++i)
    {
        reset_stopped(&wheels[i]);
        wheels[i].integral = stop_start_rpm[i] = 0.0f;
        wheels[i].ready = 0U;
        wheels[i].output = 0;
    }
}

static wheel_fault_t check_wheel(uint8_t i, uint8_t updated, uint32_t now)
{
    wheel_t *w = &wheels[i];
    w->ready = 0U;
    w->limit = COMMAND_LIMIT;
    if (!w->feedback.valid) return WHEEL_NO_FEEDBACK;
    if (braking) return WHEEL_OK;
    float rpm = wheel_feedback_rpm(i);
    if (!running)
    {
        update_stopped(w, updated, rpm, fabsf(DJI_Motors.motor_msg[i].torque_current));
        return WHEEL_OK;
    }
    w->ready = rpm > READY_MIN_ROTOR_RPM;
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
    Wheel_Debug.feedback_valid_mask = wheels[0].feedback.valid | (wheels[1].feedback.valid << 1);
    /* 首次达速须在同一周期满足两轮条件。运行中跌速只暂停新的 5 号许可。 */
    if (running && !braking && !pair_started && first == WHEEL_OK && second == WHEEL_OK)
    {
        uint32_t elapsed = now - start_tick;
        if (elapsed <= BRUSH_START_MAX_MS && wheels[0].ready && wheels[1].ready)
        {
            pair_started = 1U;
            Wheel_Debug.startup_qualified = 1U;
        }
        else if (elapsed >= BRUSH_START_MAX_MS)
        {
            if (!wheels[0].ready || elapsed > BRUSH_START_MAX_MS) first = WHEEL_START_TIMEOUT;
            if (!wheels[1].ready || elapsed > BRUSH_START_MAX_MS) second = WHEEL_START_TIMEOUT;
        }
    }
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
                Wheel_Debug.fault_current[i] = wheels[i].feedback.valid ? (int16_t)DJI_Motors.motor_msg[i].torque_current : 0;
                Wheel_Debug.fault_command[i] = i == 0U ? (int16_t)(-wheels[i].output) : wheels[i].output;
                Wheel_Debug.fault_code[i] = (uint8_t)(i == 0 ? first : second);
            }
        }
        /* 先保存故障前一周期指令，然后清除两路控制状态，不走减速斜坡。 */
        Friction_Wheel_Abort();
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

/* 两轮共用同一套 PI 和双向电流限幅，积分按轮独立保存。 */
static int16_t wheel_pi(wheel_t *w, float rpm, float reference, uint32_t dt)
{
    float error = reference - rpm;
    float p = SPEED_KP * error;
    /* 限制积分上限。饱和后只允许能让输出退出饱和的积分方向。 */
    w->integral = clamp_output(w->integral, w->limit);
    float next = w->integral + SPEED_KI_PER_MS * error * dt;
    if (!((p + next > w->limit && error > 0.0f) || (p + next < -w->limit && error < 0.0f)))
        w->integral = clamp_output(next, w->limit);
    /* 超过目标 1 输出轴 RPM 后，消除仍在正向驱动的积分余量。 */
    if (rpm > TARGET_ROTOR_RPM + PI_BLEED_ROTOR_RPM && w->integral > SPEED_KP * PI_BLEED_ROTOR_RPM)
        w->integral = SPEED_KP * PI_BLEED_ROTOR_RPM;
    return (int16_t)clamp_output(p + w->integral, w->limit);
}

can_status_t Friction_Wheel_Control(uint8_t run, uint32_t now)//
{
    uint32_t dt = now - last_control;
    if (dt > 10U) dt = 10U;
    last_control = now;
    if (running && !Friction_Wheel_Online()) Friction_Wheel_Abort();
    if (!run && running && !braking)
    {
        braking = 1U;
        stop_tick = now;
        ramp_elapsed = 0U;
        for (uint8_t i = 0; i < 2; ++i)
        {
            stop_start_rpm[i] = wheel_feedback_rpm(i);
            wheels[i].integral = 0.0f;
        }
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
            if (fabsf(rpm) <= BRAKE_END_ROTOR_RPM)
            {
                w->integral = 0.0f;
                w->output = 0;
                continue;
            }

            int16_t command = wheel_pi(w, rpm, reference, dt);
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
            w->output = wheel_pi(w, wheel_feedback_rpm(i), reference, dt);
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
