#ifndef CHASSIS_PRIVATE_H
#define CHASSIS_PRIVATE_H

#include "chassis.h"
#include "chassis_config.h"
#include "PIDtool.h"
#include "DBusSys.h"
#include <stdint.h>

/** @brief 轮序与旧车 CAN 反馈 ID 和分组控制报文槽位一致。 */
typedef enum {
    CHASSIS_LF = 0,
    CHASSIS_LR,
    CHASSIS_RR,
    CHASSIS_RF,
    CHASSIS_WHEEL_NUM
} Chassis_Wheel_Index_e;

/** @brief DBUS 归一化指令，wz 已包含航向补偿。 */
typedef struct {
    float vx;
    float vy;
    float wz;
} Chassis_Ctrl_Cmd_s;

/** @brief 单轮速度环。原始转速只用于观测，闭环统一使用 m/s。 */
typedef struct {
    pid_type_def speed_pid;
    float target_speed;
    float target_speed_mps;
    float actual_speed_mps;
    int16_t output;
} Chassis_Wheel_s;

/* 仅底盘任务访问。运动模块计算输出，电机模块更新反馈并按轮序发送。 */
extern Chassis_Wheel_s wheel[CHASSIS_WHEEL_NUM];

bool ChassisSafetyUpdate(rc_info_t *remote);
Chassis_Ctrl_Cmd_s ChassisCommandUpdate(const rc_info_t *remote);
float ChassisHeadingUpdate(Chassis_Ctrl_Cmd_s cmd, float yaw_deg, float yaw_rate_dps, uint8_t valid);
void ChassisHeadingReset(void);

void ChassisMotionReset(void);
void MecanumCalculate(Chassis_Ctrl_Cmd_s cmd);
void ChassisSpeedCalculate(void);

void ChassisMotorInit(void);
void ChassisMotorRefresh(void);
void ChassisMotorSend(void);
void ChassisMotorStop(void);

#endif // CHASSIS_PRIVATE_H
