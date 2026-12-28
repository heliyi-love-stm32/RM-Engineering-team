#include "twin_rx.h"
#include "main.h"
#include "chassis_config.h"

#define DEADZONE 50
#define CENTER_FRAMES 3U

/* Written only by CAN2 ISR. The control task copies it under a short IRQ mask. */
typedef struct {
    uint32_t tick, received, rejected, breaks;
    int16_t forward, turn;
    uint16_t seq;
    uint8_t valid;
} sample_t;
static volatile sample_t latest;
volatile twin_rx_debug_t Twin_Rx_Debug;

static uint16_t read16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

/* A1, valid, sequence, ch4, ch3. Multi-byte fields are little endian.
 * A stop, invalid frame or sequence discontinuity must survive mailbox overwrite. */
void Twin_Rx_ISR(const uint8_t *data, uint32_t now)
{
    if (!data || data[0] != 0xA1U || data[1] > 1U) goto bad;
    uint16_t seq = read16(data + 2);
    int16_t forward = (int16_t)read16(data + 4);
    int16_t turn = (int16_t)read16(data + 6);
    if (forward < -660 || forward > 660 || turn < -660 || turn > 660) goto bad;
    if (latest.valid && now - latest.tick < TWIN_TIMEOUT_MS) {
        uint16_t advance = (uint16_t)(seq - latest.seq);
        if (advance == 0U || advance > 6U) goto bad;
    } else {
        ++latest.breaks;
    }
    latest.tick = now;
    latest.seq = seq;
    latest.valid = data[1];
    latest.forward = data[1] ? forward : 0;
    latest.turn = data[1] ? turn : 0;
    ++latest.received;
    if (!latest.valid) ++latest.breaks;
    return;
bad:
    latest.valid = 0U;
    ++latest.rejected;
    ++latest.breaks;
}

static sample_t snapshot(uint32_t *now)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    sample_t s = latest;
    *now = HAL_GetTick();
    __set_PRIMASK(mask);
    return s;
}

uint8_t Twin_Rx_Online(void)
{
    uint32_t now;
    sample_t s = snapshot(&now);
    return s.valid && now - s.tick < TWIN_TIMEOUT_MS;
}

static float axis(int16_t raw)
{
    if (raw > DEADZONE) return (float)(raw - DEADZONE) / (660 - DEADZONE);
    if (raw < -DEADZONE) return (float)(raw + DEADZONE) / (660 - DEADZONE);
    return 0.0f;
}

uint8_t Twin_Rx_Step(uint8_t inhibit, float *vx, float *wz)
{
    static uint32_t last_count, last_breaks;
    static uint8_t centered, armed;
    uint32_t now;
    sample_t s = snapshot(&now);
    uint8_t online = s.valid && now - s.tick < TWIN_TIMEOUT_MS;
    float y = axis(s.forward), x = axis(s.turn);
    if (!online || inhibit || s.breaks != last_breaks) {
        centered = 0U;
        armed = 0U;
    }
    if (online && !inhibit && !armed && s.received != last_count) {
        if (x != 0.0f || y != 0.0f) centered = 0U;
        else if (++centered >= CENTER_FRAMES) armed = 1U;
    }
    last_breaks = s.breaks;
    last_count = s.received;
    *vx = armed ? -y * TWIN_MAX_FORWARD : 0.0f;
    *wz = armed ? x * Chassis_Yaw_Remoter_Polarity * TWIN_MAX_YAW : 0.0f;
    Twin_Rx_Debug = (twin_rx_debug_t){
        .received = s.received, .rejected = s.rejected,
        .age_ms = s.received ? now - s.tick : UINT32_MAX, .seq = s.seq,
        .forward = online ? s.forward : 0, .turn = online ? s.turn : 0,
        .online = online, .armed = armed, .inhibited = inhibit, .vx = *vx, .wz = *wz
    };
    return armed;
}
