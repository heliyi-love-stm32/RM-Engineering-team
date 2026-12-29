#ifndef CHASSIS_RISING_H
#define CHASSIS_RISING_H

#include "chassis_private.h"
#include "rising_config.h"
#include "IMU_Task.h"

typedef enum { RISING_STOP, RISING_NORMAL, RISING_MANUAL, RISING_FAULT, RISING_EXTEND } Rising_Mode_e;

typedef struct {
    Rising_Mode_e mode;
    bool imu_ready, tracks_ready, legs_ready;
    float pitch, pitch_rate;
    float track_target[2], track_speed[2];
    int16_t track_current[2];
    float leg_target[2], leg_angle[2], leg_torque[2];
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
