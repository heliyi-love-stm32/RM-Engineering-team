#include "twin_tx.h"
#include "can_api.h"

#define TWIN_PERIOD_MS 10U

volatile twin_tx_debug_t Twin_Tx_Debug;

/* CAN3 -> chassis CAN2. Standard 0x321, DLC 8.
 * A1 | valid | sequence LE16 | left Y (ch4) i16 LE | left X (ch3) i16 LE.
 * One latest-value frame per period, never queue a catch-up burst. */
void Twin_Tx_Step(uint32_t now, uint8_t fresh, int16_t forward, int16_t turn)
{
    static uint32_t previous;
    static uint16_t seq;
    if (now - previous < TWIN_PERIOD_MS) return;
    previous = now;

    uint8_t valid = fresh && Can_Bus_Healthy(CAN3_PORT) &&
                    forward >= -660 && forward <= 660 && turn >= -660 && turn <= 660;
    if (!valid) {
        forward = 0;
        turn = 0;
    }
    ++seq;
    can_msg_t msg = {
        .port = CAN3_PORT, .id = 0x321U, .len = 8U,
        .data = {0xA1U, valid, (uint8_t)seq, (uint8_t)(seq >> 8),
                 (uint8_t)forward, (uint8_t)((uint16_t)forward >> 8),
                 (uint8_t)turn, (uint8_t)((uint16_t)turn >> 8)}
    };
    /* Only an explicit stop may probe an error-passive bus for recovery. */
    can_status_t status = valid ? can_msg_send_classical(&msg) : can_msg_send_stop(&msg);
    Twin_Tx_Debug.valid = valid;
    Twin_Tx_Debug.forward = forward;
    Twin_Tx_Debug.turn = turn;
    Twin_Tx_Debug.seq = seq;
    Twin_Tx_Debug.status = status;
    if (status == CAN_OK) ++Twin_Tx_Debug.enqueued;
    else ++Twin_Tx_Debug.errors;
}
