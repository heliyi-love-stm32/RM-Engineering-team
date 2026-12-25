/** @file chassis.c
 *  @brief 重装底盘调度。沿用旧车拨杆、采样顺序和任务延时。
 */
#include "chassis_private.h"
#include "DBusSys.h"
#include "cmsis_os2.h"

void ChassisInit(void)
{
    ChassisMotorInit();
    ChassisMotionReset();
    ChassisHeadingReset();
}

void ChassisTask(void)
{
    // 右拨杆后挡清空控制历史，发送零电流指令。
    if (remoter.sw2 == CHASSIS_STOP_POSITION) {
        ChassisHeadingReset();
        ChassisMotionReset();
        ChassisMotorStop();
        return;
    }

    Chassis_Ctrl_Cmd_s cmd = ChassisCommandUpdate();
    MecanumCalculate(cmd);
    ChassisMotorRefresh();
    ChassisSpeedCalculate();
    ChassisMotorSend();
}

void Chassis_Task(void *argument)
{
    UNUSED(argument);
    ChassisInit();

    for (;;) {
        ChassisTask();
        osDelay(CHASSIS_TASK_PERIOD_MS);
    }
}
