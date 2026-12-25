#include "Gimbal_Control.h"
#include "Remote_control.h"
#include "cmsis_os2.h"

void Gimbal_Control_Task(void *argument)
{
    UNUSED(argument);
    Initialize_Motors();
    if (Remote_Control_Init() == 0U)
    {
        Error_Handler();
    }

    /* 上电先确认失能。所有使能与停机都由同一周期任务按反馈驱动。 */
    for (;;)
    {
        Remote_Control_Step();
        osDelay(MOTOR_CONTROL_PERIOD_MS);
    }
}
