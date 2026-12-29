/** CAN1 0x1FF 的前两个槽位控制左右履带，后两个槽位始终为零。 */
#include "chassis_rising.h"
#include "motor_DJI.h"
#include "can_api.h"
#include "task.h"

static DJI_motor_t track;
static pid_type_def speed_pid[2];
static Rising_Feedback_s feedback[2];

void TrackInit(void)
{
    track.can_cfg.port = CAN1_PORT;
    track.can_cfg.id = Rising_Motor_ALL_id;
    for (unsigned i = 0; i < 2; ++i) {
        can_msg_t *rx = &track.motor_msg[i].can_msg;
        rx->port = CAN1_PORT;
        rx->id = i == 0 ? Rising_Motor_3508_Left_id : Rising_Motor_3508_Right_id;
        can_msg_add_item(rx);
        PID_Init(&speed_pid[i], Rising_3508_PID_kp, Rising_3508_PID_ki, Rising_3508_PID_kd,
                 Rising_3508_PID_Maxout, Rising_3508_PID_Maxiout);
    }
}

bool TrackRefresh(uint32_t now)
{
    bool ready = true;
    taskENTER_CRITICAL();
    Motor_DJI_Refresh(&track);
    for (unsigned i = 0; i < 2; ++i) {
        ready &= RisingFeedbackValid(&feedback[i], &track.motor_msg[i].can_msg, now);
        rising_debug.track_speed[i] = track.motor_msg[i].motor_speed * Motor_Wheel_Trans;
    }
    taskEXIT_CRITICAL();
    return ready;
}

void TrackSend(bool manual, int16_t ch2)
{
    // 沿用 26 工程的非对称映射，只有前推超过 100 才切到全速。
    float speed = ch2 > RISING_TRACK_FULL_INPUT ? Max_Rising_Motor_Velocity
                  : ch2 * Max_Rising_Motor_Velocity / CHASSIS_RC_MAX_VALUE;
    for (unsigned i = 0; i < 2; ++i) {
        rising_debug.track_target[i] = manual ? (i == 0 ? speed : -speed) : 0.0f;
        rising_debug.track_current[i] = manual
            ? (int16_t)PID_Calc_Pos(&speed_pid[i], rising_debug.track_speed[i],
                                    rising_debug.track_target[i]) : 0;
    }
    set_motor_parameter(&track, rising_debug.track_current[0], rising_debug.track_current[1], 0, 0);
}
