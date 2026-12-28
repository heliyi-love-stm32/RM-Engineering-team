#ifndef TWIN_RX_H
#define TWIN_RX_H
#include <stdint.h>

/* Set to 0 at build time to restore the original local DBUS/keyboard control. */
#ifndef TWIN_CHASSIS_ENABLE
#define TWIN_CHASSIS_ENABLE 1
#endif
#define TWIN_DRIVE_ID 0x321U
#define TWIN_TIMEOUT_MS 60U
#define TWIN_MAX_FORWARD 1.0f  /* m/s */
#define TWIN_MAX_YAW 1.0f      /* rad/s */

typedef struct {
    uint32_t received, rejected, age_ms;
    uint16_t seq;
    int16_t forward, turn;
    uint8_t online, armed, inhibited;
    float vx, wz;
} twin_rx_debug_t;
extern volatile twin_rx_debug_t Twin_Rx_Debug;

void Twin_Rx_ISR(const uint8_t *data, uint32_t now);
uint8_t Twin_Rx_Online(void);
uint8_t Twin_Rx_Step(uint8_t inhibit, float *vx, float *wz);
#endif
