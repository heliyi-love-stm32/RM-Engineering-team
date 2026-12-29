/** CAN3 达妙 IMU。板载 BMI088 的航向解算独立运行。 */
#include "IMU_Task.h"
#include "dm_imu.h"
#include "cmsis_os2.h"
#include "task.h"
#include <string.h>

IMU_data_t IMU_data;
static DM_imu_t device;
static uint32_t euler_ms, gyro_ms;
static uint8_t have_euler, have_gyro;

uint8_t ExternalIMUGet(IMU_data_t *out, uint32_t timeout_ms)
{
    taskENTER_CRITICAL();
    uint32_t now = HAL_GetTick();
    uint8_t valid = have_euler && have_gyro &&
                    now - euler_ms <= timeout_ms && now - gyro_ms <= timeout_ms;
    *out = IMU_data;
    taskEXIT_CRITICAL();
    return valid;
}

static void ReceiveSample(void)
{
    static uint8_t last_count;
    const float rad = 3.1415f / 180.0f;
    can_msg_t *rx = &device.imu_msg.can_msg;

    // 只在新帧到达时复制，解析期间允许下一帧进入 CAN 缓冲区。
    uint8_t data[8];
    taskENTER_CRITICAL();
    if (rx->cnt == last_count || rx->len != FDCAN_DLC_BYTES_8) {
        taskEXIT_CRITICAL();
        return;
    }
    last_count = rx->cnt;
    memcpy(data, rx->data, sizeof(data));
    taskEXIT_CRITICAL();

    if (data[0] != 2U && data[0] != 3U) {
        return;
    }
    IMU_UpdateData(data);
    taskENTER_CRITICAL();
    if (data[0] == 3U) {
        IMU_data.Pitch = device.Angles.pitch * rad;
        IMU_data.Yaw = device.Angles.yaw * rad;
        IMU_data.Roll = device.Angles.roll * rad;
        euler_ms = HAL_GetTick();
        have_euler = 1U;
    } else {
        IMU_data.PitchSpeed = device.GyroscopeDataPacket.gyro[0];
        IMU_data.RollSpeed = device.GyroscopeDataPacket.gyro[1];
        IMU_data.YawSpeed = device.GyroscopeDataPacket.gyro[2];
        gyro_ms = HAL_GetTick();
        have_gyro = 1U;
    }
    taskEXIT_CRITICAL();
}

void IMU_Task(void *argument)
{
    UNUSED(argument);
    imu = &device;
    device.can_cfg.port = CAN3_PORT;
    device.can_cfg.id = 0x21;
    device.can_cfg.len = FDCAN_DLC_BYTES_4;
    device.imu_msg.can_msg.id = 0x22;
    taskENTER_CRITICAL();
    DM_IMU_Init(&device);
    taskEXIT_CRITICAL();

    uint8_t phase = 0U;
    for (;;) {
        ReceiveSample();
        // 与腿部共用 CAN3，串行提交发送请求。每五次请求一次欧拉角。
        taskENTER_CRITICAL();
        IMU_RequestData(&device, device.can_cfg.id, phase == 0U ? 3U : 2U);
        taskEXIT_CRITICAL();
        phase = (phase + 1U) % 5U;
        osDelay(1U);
    }
}
