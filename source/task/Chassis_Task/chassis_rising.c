/** 手动上岛。履带与腿共用本周期的 DBUS 和反馈有效性判断。 */
#include "chassis_rising.h"
#include "task.h"

Rising_Debug_s rising_debug;

void ChassisRisingInit(void)
{
    TrackInit();
    LegInit();
}

// 调用方在同一临界区内检查帧计数并解析数据。
bool RisingFeedbackValid(Rising_Feedback_s *state, const can_msg_t *rx, uint32_t now)
{
    if (state->count != rx->cnt) {
        state->count = rx->cnt;
        state->seen = rx->len == FDCAN_DLC_BYTES_8;
        state->last_ms = now;
    }
    if (now - state->last_ms > RISING_FEEDBACK_TIMEOUT_MS) {
        state->seen = false;
    }
    return state->seen;
}

bool ChassisRisingUpdate(const rc_info_t *remote)
{
    IMU_data_t sample;
    uint32_t now = HAL_GetTick();
    rising_debug.imu_ready = ExternalIMUGet(&sample, RISING_FEEDBACK_TIMEOUT_MS);
    rising_debug.pitch = sample.Pitch;
    rising_debug.pitch_rate = sample.PitchSpeed;
    rising_debug.tracks_ready = TrackRefresh(now);
    rising_debug.legs_ready = LegRefresh(now, remote != NULL);

    Rising_Mode_e mode = RISING_STOP;
    if (remote != NULL && remote->sw2 == RISING_SWITCH_FRONT) {
        if (!rising_debug.imu_ready || !rising_debug.legs_ready || !rising_debug.tracks_ready) {
            mode = RISING_FAULT;
        } else {
            mode = remote->sw1 == RISING_EXTEND_SWITCH ? RISING_EXTEND : RISING_MANUAL;
        }
    } else if (remote != NULL) {
        // 中挡由左拨杆独立伸收腿，不依赖履带或外置 IMU。
        mode = remote->sw1 == RISING_EXTEND_SWITCH ? RISING_EXTEND : RISING_NORMAL;
    }

    rising_debug.mode = mode;
    // 固定伸腿时履带零电流，四轮继续接受手动指令。
    TrackSend(mode == RISING_MANUAL, remote ? remote->ch2 : 0);
    LegUpdate(rising_debug.legs_ready ? mode : RISING_STOP, &sample);
    return mode == RISING_NORMAL || mode == RISING_MANUAL || mode == RISING_EXTEND;
}
