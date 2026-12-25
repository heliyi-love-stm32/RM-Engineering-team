#include "arm_feedback_uart.h"

#include "stm32h7xx_hal.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>

#define ARM_FEEDBACK_MAGIC0       0xA5U
#define ARM_FEEDBACK_MAGIC1       0x5AU
#define ARM_FEEDBACK_VERSION      1U
#define ARM_FEEDBACK_FLOAT_COUNT  12U
#define ARM_FEEDBACK_PAYLOAD_SIZE (ARM_FEEDBACK_FLOAT_COUNT * sizeof(float))
#define ARM_FEEDBACK_FRAME_SIZE   (6U + ARM_FEEDBACK_PAYLOAD_SIZE + 2U)

/* 电机坐标到 URDF/MuJoCo 坐标的方向映射。这里只作用于 UART7 输出副本。 */
static const float feedback_polarity[6] = {-1.0f, 1.0f, -1.0f,
                                           -1.0f, -1.0f, -1.0f};

static uint16_t crc16_ccitt(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    while (length-- > 0U) {
        crc ^= (uint16_t)(*data++) << 8;
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) != 0U ? (uint16_t)((crc << 1) ^ 0x1021U)
                                         : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

void Arm_Feedback_UART_Publish(const float position[6], const float velocity[6],
                               uint8_t valid_mask)
{
    static uint8_t sequence = 0U;
    static uint8_t reference_mask = 0U;
    static float reference_position[6] = {0};
    uint8_t frame[ARM_FEEDBACK_FRAME_SIZE];
    float feedback_position[6] = {0};
    float feedback_velocity[6] = {0};
    const uint16_t payload_size = (uint16_t)ARM_FEEDBACK_PAYLOAD_SIZE;

    for (uint8_t joint_index = 0U; joint_index < 6U; ++joint_index) {
        const uint8_t joint_bit = (uint8_t)(1U << joint_index);
        if ((valid_mask & joint_bit) == 0U) {
            /* 尚未收到该电机的 CAN 数据，禁止把空缓存作为 -12.5 rad 上报。 */
            continue;
        }
        if ((reference_mask & joint_bit) == 0U) {
            /* 首帧只建立观察零点，不修改电机自身零点或控制目标。 */
            reference_position[joint_index] = position[joint_index];
            reference_mask |= joint_bit;
        }
        feedback_position[joint_index] = feedback_polarity[joint_index] *
            (position[joint_index] - reference_position[joint_index]);
        feedback_velocity[joint_index] = feedback_polarity[joint_index] *
            velocity[joint_index];
    }

    frame[0] = ARM_FEEDBACK_MAGIC0;
    frame[1] = ARM_FEEDBACK_MAGIC1;
    frame[2] = ARM_FEEDBACK_VERSION;
    frame[3] = sequence++;
    frame[4] = (uint8_t)(payload_size & 0xFFU);
    frame[5] = (uint8_t)(payload_size >> 8);
    memcpy(&frame[6], feedback_position, 6U * sizeof(float));
    memcpy(&frame[6 + 6U * sizeof(float)], feedback_velocity, 6U * sizeof(float));

    const uint16_t crc = crc16_ccitt(frame, (uint16_t)(ARM_FEEDBACK_FRAME_SIZE - 2U));
    frame[ARM_FEEDBACK_FRAME_SIZE - 2U] = (uint8_t)(crc & 0xFFU);
    frame[ARM_FEEDBACK_FRAME_SIZE - 1U] = (uint8_t)(crc >> 8);

    /* UART7 RX remains dedicated to the custom controller.  This function
     * only uses UART7 TX to report measured motor state to the mini PC. */
    (void)HAL_UART_Transmit(&huart7, frame, (uint16_t)sizeof(frame), 2U);
}
