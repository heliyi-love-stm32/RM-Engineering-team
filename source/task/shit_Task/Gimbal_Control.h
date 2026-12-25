#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H

#include "motor_DM.h"

#define MOTOR_CONTROL_PERIOD_MS 1U

extern DM_motor_t DM4310_Motors[2];

void Initialize_Motors(void);
void Gimbal_Control_Task(void *argument);

#endif
