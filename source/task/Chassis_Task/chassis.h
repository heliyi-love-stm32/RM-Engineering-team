#ifndef CHASSIS_H
#define CHASSIS_H

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 在底盘任务启动时注册轮电机，初始化速度环及航向锁定状态。 */
void ChassisInit(void);

/** @brief 执行一轮底盘控制。须在 ChassisInit 后由同一任务调用。 */
void ChassisTask(void);

/** @brief FreeRTOS 入口，保留 CubeMX 任务名及相对延时。 */
void Chassis_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif // CHASSIS_H
