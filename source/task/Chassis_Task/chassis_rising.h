#ifndef CHASSIS_RISING_H
#define CHASSIS_RISING_H

#include "chassis_private.h"
#include "rising_config.h"
#include "IMU_Task.h"

typedef enum { RISING_STOP, RISING_NORMAL, RISING_MANUAL, RISING_FAULT, RISING_EXTEND } Rising_Mode_e;

// 仅供 Ozone 观察。未标定足端力，不能由此确认已经支撑。
typedef enum {
    LEG_CONTACT_UNKNOWN = 0,   // 反馈无效、未使能或故障
    LEG_CONTACT_OBSERVING,     // 有效，尚未达到疑似接触条件
    LEG_CONTACT_SUSPECTED      // 持续低速、高负载
} Leg_Contact_Debug_e;

typedef struct {
    Rising_Mode_e mode;
    bool imu_ready, tracks_ready, legs_ready;
    float pitch, pitch_rate;
    float track_target[2], track_speed[2];
    int16_t track_current[2];
    float leg_target[2], leg_angle[2], leg_torque[2];
    // 左 0、右 1。leg_torque 是指令，以下反馈保留最近一帧的原始符号。
    float leg_feedback_torque[2], leg_speed[2];
    bool leg_feedback_valid[2];
    Leg_Contact_Debug_e leg_contact[2];
} Rising_Debug_s;

extern Rising_Debug_s rising_debug;

void ChassisRisingInit(void);
// NULL 表示停机。返回 false 时四轮也必须停机。
bool ChassisRisingUpdate(const rc_info_t *remote);

typedef struct {
    uint32_t last_ms;
    uint8_t count;
    bool seen;
} Rising_Feedback_s;

bool RisingFeedbackValid(Rising_Feedback_s *state, const can_msg_t *rx, uint32_t now);

void TrackInit(void);
bool TrackRefresh(uint32_t now);
void TrackSend(bool manual, int16_t ch2);

void LegInit(void);
bool LegRefresh(uint32_t now, bool allow_enable);
void LegUpdate(Rising_Mode_e mode, const IMU_data_t *sample);

#endif
