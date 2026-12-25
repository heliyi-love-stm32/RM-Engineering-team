#include "friction_wheel.h"
#include "motor_feedback.h"
#include "remote_group.h"
#include <math.h>

/* C620 反馈为转子 RPM。仅在双电机台架版把输出轴目标和保护值换到转子侧。 */
#if REMOTE_3508_TEST_ONLY
#define P19_RATIO               (3591.0f / 187.0f)
#define TARGET_ROTOR_RPM        (30.0f * P19_RATIO)
#define READY_ERROR_ROTOR_RPM   (1.0f * P19_RATIO)
#define RUN_ERROR_ROTOR_RPM     (6.0f * P19_RATIO)
#define MAX_ROTOR_RPM           (36.0f * P19_RATIO)
#define RAMP_MS                 700U
static uint32_t ramp_elapsed;
volatile wheel_bench_debug_t Wheel_Debug;
#else
/* 整机版保持原来的转子速度单位。 */
#define TARGET_ROTOR_RPM        30.0f
#define READY_ERROR_ROTOR_RPM    1.0f
#define RUN_ERROR_ROTOR_RPM      6.0f
#define MAX_ROTOR_RPM           60.0f
#endif

/* PI 按转子 RPM 计算。电流均为 C620 原始计数。 */
#define SPEED_KP                5.0f
#define SPEED_KI_PER_MS         0.02f
#define COMMAND_LIMIT        1000.0f
#define TEMP_DERATE_C            60U
#define TEMP_TRIP_C              80U
#define CURRENT_DERATE          800.0f
#define CURRENT_TRIP           1500.0f
#define START_TIMEOUT_MS       1500U
#define READY_FRAMES              3U
#define STALL_ROTOR_RPM           2.0f
#define STALL_LOAD              120.0f
#define STALL_TIME_MS           400U
#define RUN_ERROR_TIME_MS       200U

typedef struct
{
    motor_feedback_t feedback;
    float integral, limit;
    int16_t output;
    uint32_t last_moving, last_tracking;
    uint8_t ready_frames, stopped_frames;
} wheel_t;

static wheel_t wheels[2];
static uint8_t running, reached, zero_sent;
static uint32_t start_tick, last_control;

void Friction_Wheel_Init(void)
{
    wheels[0] = wheels[1] = (wheel_t){0};
    running = reached = zero_sent = 0U;
#if REMOTE_3508_TEST_ONLY
    ramp_elapsed = 0U;
    Wheel_Debug = (wheel_bench_debug_t){0};
#endif
}

void Friction_Wheel_Start(uint32_t now)
{
#if REMOTE_3508_TEST_ONLY
    ramp_elapsed = 0U;
    Wheel_Debug = (wheel_bench_debug_t){0};
#endif
    running = 1U;
    reached = zero_sent = 0U;
    start_tick = now;
    last_control = now - 1U;
    for (uint8_t i = 0; i < 2; ++i)
    {
        wheel_t *w = &wheels[i];
        w->last_moving = w->last_tracking = now;
        w->integral = 0.0f;
        w->ready_frames = w->stopped_frames = 0U;
    }
}

uint8_t Friction_Wheel_Ready(void)
{
    return running && wheels[0].ready_frames >= READY_FRAMES &&
           wheels[1].ready_frames >= READY_FRAMES;
}

/* DJI 没有失能状态位，仅确认已发零电流且两轮反馈低速、低电流。 */
uint8_t Friction_Wheel_Stopped(void)
{
    return !running && zero_sent && wheels[0].feedback.valid && wheels[1].feedback.valid &&
           wheels[0].stopped_frames >= READY_FRAMES && wheels[1].stopped_frames >= READY_FRAMES;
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
    if (fabsf(rpm) > MAX_ROTOR_RPM) return WHEEL_OVERSPEED;

    float thermal = temp <= TEMP_DERATE_C ? 1.0f :
                    (float)(TEMP_TRIP_C - temp) / (TEMP_TRIP_C - TEMP_DERATE_C);
    float load = current <= CURRENT_DERATE ? 1.0f :
                 (CURRENT_TRIP - current) / (CURRENT_TRIP - CURRENT_DERATE);
    w->limit = COMMAND_LIMIT * (thermal < load ? thermal : load);

    if (!running)
    {
        if (!zero_sent || fabsf(rpm) > STALL_ROTOR_RPM || current >= STALL_LOAD)
            w->stopped_frames = 0U;
        else if (updated && w->stopped_frames < READY_FRAMES)
            w->stopped_frames++;
        return WHEEL_OK;
    }
    if (error > READY_ERROR_ROTOR_RPM)
        w->ready_frames = 0U;
    else if (updated && w->ready_frames < READY_FRAMES)
        w->ready_frames++;

    if (fabsf(rpm) > STALL_ROTOR_RPM ||
        (current < STALL_LOAD && fabsf((float)w->output) < STALL_LOAD))
        w->last_moving = now;
    else if (now - w->last_moving >= STALL_TIME_MS)
        return WHEEL_STALL;

    if (!reached || error <= RUN_ERROR_ROTOR_RPM)
        w->last_tracking = now;
    else if (now - w->last_tracking >= RUN_ERROR_TIME_MS)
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

    wheel_fault_t first = check_wheel(0U, updated[0], now);
    wheel_fault_t second = check_wheel(1U, updated[1], now);
#if REMOTE_3508_TEST_ONLY
    for (uint8_t i = 0; i < 2; ++i)
    {
        float rpm = DJI_Motors.motor_msg[i].motor_speed / P19_RATIO;
        Wheel_Debug.output_rpm[i] = rpm;
        if (running && wheels[i].feedback.valid && fabsf(rpm) > Wheel_Debug.peak_abs_output_rpm[i])
            Wheel_Debug.peak_abs_output_rpm[i] = fabsf(rpm);
    }
#endif
    if (running && !reached && first == WHEEL_OK && second == WHEEL_OK)
    {
        uint32_t elapsed = now - start_tick;
        uint8_t ready = Friction_Wheel_Ready();
        if (ready && elapsed <= START_TIMEOUT_MS)
            reached = 1U;
        else if (elapsed >= START_TIMEOUT_MS)
        {
            /* 即使任务错过了截止时刻，也不接受超时后首次达速。 */
            if (ready || wheels[0].ready_frames < READY_FRAMES) first = WHEEL_START_TIMEOUT;
            if (ready || wheels[1].ready_frames < READY_FRAMES) second = WHEEL_START_TIMEOUT;
        }
    }
    if (first != WHEEL_OK || second != WHEEL_OK)
    {
#if REMOTE_3508_TEST_ONLY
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
#endif
        wheels[0].stopped_frames = wheels[1].stopped_frames = 0U;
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

static int16_t wheel_pi(wheel_t *w, float rpm, float reference, uint32_t dt)
{
    float error = reference - rpm;
    float p = SPEED_KP * error;
    /* 降额时先收紧积分上限。饱和后只允许能让输出退出饱和的积分方向。 */
    w->integral = clamp_output(w->integral, w->limit);
    float next = w->integral + SPEED_KI_PER_MS * error * dt;
    if (!((p + next > w->limit && error > 0.0f) || (p + next < -w->limit && error < 0.0f)))
        w->integral = clamp_output(next, w->limit);
#if REMOTE_3508_TEST_ONLY
    /* 超过目标 1 输出轴 RPM 后，消除仍在正向驱动的积分余量。 */
    if (rpm > TARGET_ROTOR_RPM + READY_ERROR_ROTOR_RPM && w->integral > SPEED_KP * READY_ERROR_ROTOR_RPM)
        w->integral = SPEED_KP * READY_ERROR_ROTOR_RPM;
#endif
    return (int16_t)clamp_output(p + w->integral, w->limit);
}

can_status_t Friction_Wheel_Control(uint8_t run, uint32_t now)
{
    uint32_t dt = now - last_control;
    if (dt > 10U) dt = 10U;
    last_control = now;
    if (!run) running = reached = 0U;

    float reference = TARGET_ROTOR_RPM;
#if REMOTE_3508_TEST_ONLY
    /* 启动时用平滑斜坡，停止路径不经过斜坡。两轮共用速度目标，各自闭环。 */
    ramp_elapsed = running ? ramp_elapsed + dt : 0U;
    if (ramp_elapsed > RAMP_MS) ramp_elapsed = RAMP_MS;
    float x = (float)ramp_elapsed / RAMP_MS;
    reference *= x * x * (3.0f - 2.0f * x);
    Wheel_Debug.reference_output_rpm = reference / P19_RATIO;
#endif

    for (uint8_t i = 0; i < 2; ++i)
    {
        wheel_t *w = &wheels[i];
        if (running)
        {
            w->output = wheel_pi(w, DJI_Motors.motor_msg[i].motor_speed, reference, dt);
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
