/** @file chassis_heading.c
 *  @brief 航向误差比例控制与陀螺仪阻尼，输出送入已有麦轮控制。 */
#include "chassis_private.h"
#include "tool.h"
#include <math.h>

static float target_yaw_deg;
static uint8_t heading_locked;

void ChassisHeadingReset(void)
{
    heading_locked = 0U;
}

/** @brief 平移时锁定首次有效航向。手动旋转优先，停止平移时释放锁定。
 *  @return 归一化旋转指令。仅自动纠偏受 CHASSIS_HEADING_MAX_OUTPUT 限制。
 */
float ChassisHeadingUpdate(Chassis_Ctrl_Cmd_s cmd, float yaw_deg, float yaw_rate_dps, uint8_t imu_valid)
{
    float vx = cmd.vx;
    float vy = cmd.vy;
    float wz = cmd.wz;
    float error;
    float output;
    if (!isfinite(vx) || !isfinite(vy) || !isfinite(wz)) {
        ChassisHeadingReset();
        return 0.0f;
    }
    wz = limit(wz, -1.0f, 1.0f);
    if (fabsf(wz) > CHASSIS_HEADING_INPUT_DEADBAND) {
        ChassisHeadingReset();
        return wz;
    }
    if (!CHASSIS_HEADING_ENABLE || !imu_valid ||
        !isfinite(yaw_deg) || !isfinite(yaw_rate_dps) ||
        (fabsf(vx) <= CHASSIS_HEADING_INPUT_DEADBAND &&
         fabsf(vy) <= CHASSIS_HEADING_INPUT_DEADBAND)) {
        ChassisHeadingReset();
        return 0.0f;
    }
    if (!heading_locked) {
        target_yaw_deg = yaw_deg;
        heading_locked = 1U;
    }
    /* 跨越 ±180 度时沿最短方向纠偏，避免一次产生接近整圈误差。 */
    error = remainderf(target_yaw_deg - yaw_deg, 360.0f);
    if (fabsf(error) <= CHASSIS_HEADING_ERROR_DEADBAND_DEG) {
        error = 0.0f;
    }
    output = CHASSIS_HEADING_OUTPUT_SIGN *
             (CHASSIS_HEADING_KP * error - CHASSIS_HEADING_KD * yaw_rate_dps);
    return limit(output, -CHASSIS_HEADING_MAX_OUTPUT, CHASSIS_HEADING_MAX_OUTPUT);
}
