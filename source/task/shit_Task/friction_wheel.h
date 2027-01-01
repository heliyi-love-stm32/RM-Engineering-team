#ifndef FRICTION_WHEEL_H
#define FRICTION_WHEEL_H

#include "motor_DJI.h"

extern DJI_motor_t DJI_Motors;

typedef enum
{
    WHEEL_OK,
    WHEEL_NO_FEEDBACK,
    WHEEL_HOT,
    WHEEL_OVERCURRENT,
    WHEEL_OVERSPEED,
    WHEEL_STALL,
    WHEEL_SPEED_ERROR,
    WHEEL_START_TIMEOUT,
    WHEEL_SEND_FAILED
} wheel_fault_t;

/* 供 Ozone Watch 使用。故障快照保留到下次人工启动。 */
typedef struct
{
    float reference_output_rpm;
    float output_rpm[2];
    float peak_abs_output_rpm[2];
    uint32_t fault_after_ms;
    int16_t fault_rotor_rpm[2];
    int16_t fault_current[2];
    int16_t fault_command[2];
    uint8_t fault_code[2];
    uint8_t feedback_valid_mask; /* 位 0/1 分别为当前 1/2 号反馈状态。 */
    uint8_t startup_qualified;
} wheel_bench_debug_t;

extern volatile wheel_bench_debug_t Wheel_Debug;

/* 启动后 0～5000 ms，每 100 ms 记录一组。下标 0、1 分别对应 1、2 号。
 * command 是上一周期的电流指令，current 是反馈，均为 C620 原始计数。
 * valid_mask 的位 0、1 标记对应反馈有效。仅查看 count 以内的记录。 */
#define BRUSH_START_MAX_MS 5000U
#define STARTUP_SAMPLE_MS 100U
#define WHEEL_STARTUP_SAMPLES (BRUSH_START_MAX_MS / STARTUP_SAMPLE_MS + 1U)
typedef struct
{
    uint16_t elapsed_ms;
    uint16_t valid_mask;
    int16_t rotor_rpm[2];
    int16_t current[2];
    int16_t command[2];
} wheel_startup_sample_t;

typedef struct
{
    uint32_t sequence;
    uint32_t count;
    wheel_startup_sample_t samples[WHEEL_STARTUP_SAMPLES];
} wheel_startup_log_t;
extern volatile wheel_startup_log_t Wheel_Startup;

void Friction_Wheel_Init(void);
void Friction_Wheel_Start(uint32_t now);
/* 故障停机跳过正常减速。随后调用 Control 发送零电流。 */
void Friction_Wheel_Abort(void);
wheel_fault_t Friction_Wheel_Refresh(uint32_t now);
/* 两台电机均有有效反馈；调用前应先执行 Friction_Wheel_Refresh。 */
uint8_t Friction_Wheel_Online(void);
uint8_t Friction_Wheel_Braking(void);
uint8_t Friction_Wheel_Ready(void);
uint8_t Friction_Wheel_Stopped(void);
can_status_t Friction_Wheel_Control(uint8_t run, uint32_t now);

#endif
