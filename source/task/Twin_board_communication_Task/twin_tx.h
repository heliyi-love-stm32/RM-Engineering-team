#ifndef TWIN_TX_H
#define TWIN_TX_H
#include <stdint.h>
typedef struct {
    uint32_t enqueued, errors;
    int16_t forward, turn;
    uint16_t seq;
    uint8_t valid, status;
} twin_tx_debug_t;
extern volatile twin_tx_debug_t Twin_Tx_Debug;
void Twin_Tx_Step(uint32_t now, uint8_t fresh, int16_t forward, int16_t turn);
#endif
