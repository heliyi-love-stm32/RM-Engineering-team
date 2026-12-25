/** @file chassis_motion.c
 *  @brief 麦轮逆解、轮速等比例限幅与独立速度环。
 */
#include "chassis_private.h"
#include "omni_mecanum_kinematics.h"
#include "tool.h"
#include <math.h>
#include <string.h>

_Static_assert(CHASSIS_LF == MOTORLF && CHASSIS_LR == MOTORLB && CHASSIS_RR == MOTORRB &&
               CHASSIS_RF == MOTORRF && CHASSIS_WHEEL_NUM == 4, "Check mecanum wheel order");

Chassis_Wheel_s wheel[CHASSIS_WHEEL_NUM];

/** @brief 初始化和拨杆急停共用同一套速度环复位逻辑。 */
void ChassisMotionReset(void)
{
    memset(wheel, 0, sizeof(wheel));
    for (uint32_t i = 0; i < CHASSIS_WHEEL_NUM; ++i) {
        PID_Init(&wheel[i].speed_pid, CHASSIS_WHEEL_SPEED_PID_KP, CHASSIS_WHEEL_SPEED_PID_KI,
                 CHASSIS_WHEEL_SPEED_PID_KD, CHASSIS_WHEEL_SPEED_PID_MAX_OUT, CHASSIS_WHEEL_SPEED_PID_MAX_IOUT);
    }
}

/** @brief 对所有轮速应用相同的缩放比例，保留合成运动方向。 */
static void LimitWheelSpeed(float target_mps[CHASSIS_WHEEL_NUM])
{
    float max_target = 0.0f;
    for (uint32_t i = 0; i < CHASSIS_WHEEL_NUM; ++i) {
        float speed = fabsf(target_mps[i]);
        if (speed > max_target) {
            max_target = speed;
        }
    }

    if (max_target > CHASSIS_WHEEL_MAX_LINEAR_SPEED_MPS) {
        float scale = CHASSIS_WHEEL_MAX_LINEAR_SPEED_MPS / max_target;
        for (uint32_t i = 0; i < CHASSIS_WHEEL_NUM; ++i) {
            target_mps[i] *= scale;
        }
    }
}

/** @brief 保留旧车的旋转幅值和速度换算顺序，调用通用麦轮逆解。 */
void MecanumCalculate(Chassis_Ctrl_Cmd_s cmd)
{
    basic_vector_t motion;
    float target_mps[CHASSIS_WHEEL_NUM];
    motion.x = limit(cmd.vx, -1.0f, 1.0f) * CHASSIS_WHEEL_MAX_LINEAR_SPEED_MPS;
    motion.y = limit(cmd.vy, -1.0f, 1.0f) * CHASSIS_WHEEL_MAX_LINEAR_SPEED_MPS;
    motion.wz = limit(cmd.wz, -1.0f, 1.0f) * CHASSIS_WHEEL_MAX_ROTATION_RAW *
                CHASSIS_WHEEL_SPEED_TO_MPS / MOTOR_DISTANCE_TO_CENTER;

    omni_mecanum_kinematics(&motion, target_mps);
    LimitWheelSpeed(target_mps);
    for (uint32_t i = 0; i < CHASSIS_WHEEL_NUM; ++i) {
        wheel[i].target_speed_mps = target_mps[i];
        wheel[i].target_speed = target_mps[i] / CHASSIS_WHEEL_SPEED_TO_MPS;
    }
}

/** @brief 计算速度环输出，发送由底盘任务统一调度。 */
void ChassisSpeedCalculate(void)
{
    for (uint32_t i = 0; i < CHASSIS_WHEEL_NUM; ++i) {
        Chassis_Wheel_s *motor = &wheel[i];
        motor->output = (int16_t)PID_Calc_Pos(&motor->speed_pid, motor->actual_speed_mps, motor->target_speed_mps);
    }
}
