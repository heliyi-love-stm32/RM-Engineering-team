#ifndef ARM_FEEDBACK_UART_H
#define ARM_FEEDBACK_UART_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void Arm_Feedback_UART_Publish(const float position[6], const float velocity[6],
                               uint8_t valid_mask);

#ifdef __cplusplus
}
#endif

#endif
