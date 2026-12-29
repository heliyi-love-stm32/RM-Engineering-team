#ifndef IMU_TASK_H
#define IMU_TASK_H

#include "arm_math_types.h"

#include <stdint.h>
typedef struct
{
    float32_t Yaw;
    float32_t Pitch;
    float32_t Roll;
    float32_t PitchSpeed;
    float32_t RollSpeed;
    float32_t YawSpeed;
}IMU_data_t;

extern IMU_data_t IMU_data;
// 仅在欧拉角和角速度都有效时返回 1，角度为 rad。
uint8_t ExternalIMUGet(IMU_data_t *out, uint32_t timeout_ms);

void IMU_Task(void *argument);
#endif /* IMU_TASK_H */
