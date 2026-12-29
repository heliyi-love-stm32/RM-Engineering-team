/** @file chassis_command.c
 *  @brief 从 IMU 快照和 DBUS 摇杆生成本周期运动指令。
 */
#include "chassis_private.h"
#include "IMUtool.h"
#include "rising_config.h"

/** @brief 摇杆来自本轮安全检查使用的快照。无符号时间差允许 HAL 毫秒计数回绕。 */
Chassis_Ctrl_Cmd_s ChassisCommandUpdate(const rc_info_t *remote)
{
    Chassis_Ctrl_Cmd_s cmd;
    cmd.vx = (float)remote->ch2 / CHASSIS_RC_MAX_VALUE;
    cmd.vy = (float)remote->ch1 / CHASSIS_RC_MAX_VALUE;
    // 只反转左摇杆的手动旋转输入，保留自动航向纠偏的符号。
    cmd.wz = -(float)remote->ch3 / CHASSIS_RC_MAX_VALUE;
    if (remote->sw2 == RISING_SWITCH_FRONT) {
        // 上岛采用手动旋转，退出后重新锁定当前航向。
        ChassisHeadingReset();
        return cmd;
    }

    IMU_Heading_t heading = {0};
    uint8_t valid = IMU_GetHeading(&heading);
    valid = valid && ((uint32_t)(HAL_GetTick() - heading.update_ms) <= CHASSIS_HEADING_TIMEOUT_MS);

    cmd.wz = ChassisHeadingUpdate(cmd, heading.yaw_deg, heading.yaw_rate_dps, valid);
    return cmd;
}
