/** @file chassis.c
 *  @brief 重装底盘调度。沿用旧车拨杆、采样顺序和任务延时。
 */
#include "chassis_private.h"
#include "chassis_rising.h"
#include "cmsis_os2.h"
#include "task.h"

void ChassisInit(void)
{
    // CAN 中断也遍历接收链表，注册期间禁止并发访问。
    taskENTER_CRITICAL();
    ChassisMotorInit();
    ChassisRisingInit();
    taskEXIT_CRITICAL();
    ChassisMotionReset();
    ChassisHeadingReset();
}

void ChassisTask(void)
{
    // 安全判断和运动解算使用同一帧。离线或右拨杆后挡时每周期发送零电流。
    rc_info_t remote;
    bool online = ChassisSafetyUpdate(&remote);
    if (!ChassisRisingUpdate(online ? &remote : NULL)) {
        ChassisHeadingReset();
        ChassisMotionReset();
        ChassisMotorStop();
        return;
    }

    Chassis_Ctrl_Cmd_s cmd = ChassisCommandUpdate(&remote);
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
