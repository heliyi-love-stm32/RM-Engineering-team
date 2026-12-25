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

/* 双 3508 台架版供 Ozone Watch 使用。故障快照保留到下次人工启动。 */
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
} wheel_bench_debug_t;

extern volatile wheel_bench_debug_t Wheel_Debug;

void Friction_Wheel_Init(void);
void Friction_Wheel_Start(uint32_t now);
wheel_fault_t Friction_Wheel_Refresh(uint32_t now);
uint8_t Friction_Wheel_Ready(void);
uint8_t Friction_Wheel_Stopped(void);
can_status_t Friction_Wheel_Control(uint8_t run, uint32_t now);

#endif
