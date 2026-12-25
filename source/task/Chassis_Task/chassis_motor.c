/** @file chassis_motor.c
 *  @brief 管理四个 M3508 的驱动实例、反馈和分组控制报文。
 */
#include "chassis_private.h"
#include "motor_DJI.h"
#include <string.h>

static DJI_motor_t wheel_motor;
static uint8_t motor_ready;

/** @brief 按左前、左后、右后、右前的槽位注册旧车 CAN 反馈。 */
void ChassisMotorInit(void)
{
    static const uint32_t feedback_id[CHASSIS_WHEEL_NUM] = {
        [CHASSIS_LF] = CHASSIS_WHEEL_FEEDBACK_ID_LF,
        [CHASSIS_LR] = CHASSIS_WHEEL_FEEDBACK_ID_LR,
        [CHASSIS_RR] = CHASSIS_WHEEL_FEEDBACK_ID_RR,
        [CHASSIS_RF] = CHASSIS_WHEEL_FEEDBACK_ID_RF,
    };

    memset(&wheel_motor, 0, sizeof(wheel_motor));
    wheel_motor.can_cfg.port = CHASSIS_WHEEL_CAN_PORT;
    wheel_motor.can_cfg.id = CHASSIS_WHEEL_CONTROL_ID;
    for (uint32_t i = 0; i < CHASSIS_WHEEL_NUM; ++i) {
        wheel_motor.motor_msg[i].can_msg.port = CHASSIS_WHEEL_CAN_PORT;
        wheel_motor.motor_msg[i].can_msg.id = feedback_id[i];
    }
    Motor_DJI_Init(&wheel_motor);
    motor_ready = 1U;
}

/** @brief 将电机原始转速按旧车标定系数换算为轮端线速度。 */
void ChassisMotorRefresh(void)
{
    if (!motor_ready) {
        return;
    }
    Motor_DJI_Refresh(&wheel_motor);
    for (uint32_t i = 0; i < CHASSIS_WHEEL_NUM; ++i) {
        wheel[i].actual_speed_mps = wheel_motor.motor_msg[i].motor_speed * CHASSIS_WHEEL_SPEED_TO_MPS;
    }
}

/** @brief 每周期发送一帧，四个槽位与注册时的反馈顺序一致。 */
void ChassisMotorSend(void)
{
    if (motor_ready) {
        set_motor_parameter(&wheel_motor, wheel[CHASSIS_LF].output, wheel[CHASSIS_LR].output,
                            wheel[CHASSIS_RR].output, wheel[CHASSIS_RF].output);
    }
}

/** @brief 输出零电流，不执行闭环制动。 */
void ChassisMotorStop(void)
{
    for (uint32_t i = 0; i < CHASSIS_WHEEL_NUM; ++i) {
        wheel[i].output = 0;
    }
    ChassisMotorSend();
}
