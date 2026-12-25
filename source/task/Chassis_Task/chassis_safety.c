/** @file chassis_safety.c
 *  @brief 每周期检查 DBUS 有效期与右拨杆，恢复首个有效帧即可控制。
 */
#include "chassis_private.h"

bool ChassisSafetyUpdate(rc_info_t *remote)
{
    return DBusGetSnapshot(remote) && remote->sw2 != CHASSIS_STOP_POSITION;
}
