#include "tone_selector.h"
#include <math.h>
#include <string.h>

#define STEP_RAD 1.04719755f
//#define DM5_DIRECTION_POLARITY (-1.0f)
#define FORWARD_TRAVEL_MS 200.0f
#define REVERSE_TRAVEL_MS 250.0f
#define FORWARD_CHECK_MS 500U
#define FORWARD_TIMEOUT_MS 900U
#define REVERSE_TIMEOUT_MS 250U
#define POSITION_TOLERANCE_RAD 0.025f
#define MIN_PROGRESS_RAD 0.01f
#define NO_PROGRESS_MS 300U
#define STALL_SPEED_RAD_S 0.10f
#define REVERSE_MIN_GAP_RAD 0.34906585f /* 20 degrees */
#define REVERSE_MAX_SAMPLE_AGE_MS 30U

static float target, best_error, still_position;
static uint32_t started, deadline, progress_tick, still_since;
static uint8_t reversing;

/* Requires continuous output radians in p_m (RID 0x50) and absolute float
 * position commands in the same coordinate system. No zero or flash writes. */
#define QUERY_PERIOD_MS 5U
#define POSITION_MAX_AGE_MS 35U
static volatile uint8_t waiting, received;
static volatile uint32_t reply_bits;
static uint32_t request_tick, sample_tick;
static uint8_t querying, samples, bad_sample;
static float shaft;
volatile uint32_t DM5_PositionReplies, DM5_PositionRejects;
volatile uint8_t DM5_PositionValid;

uint8_t Tone_Selector_RegisterReply(const can_msg_t *slot, const uint8_t *data, uint8_t len)
{
    if (slot != &Tone_Selector_Motor.motor_msg.can_msg || len != 8U ||
        data[0] != 5U || data[1] != 0U || data[2] != 0x33U || data[3] != 0x50U)
        return 0U;
    if (waiting)
    {
        uint32_t bits;
        memcpy(&bits, data + 4, sizeof(bits));
        reply_bits = bits;
        received = 1U;
        waiting = 0U;
    }
    return 1U;
}

uint8_t Tone_Selector_Poll(uint32_t now, uint8_t poll)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t fresh = received;
    uint32_t bits = reply_bits;
    received = 0U;
    if (!poll || now - request_tick >= QUERY_PERIOD_MS) waiting = 0U;
    __set_PRIMASK(mask);
    if (!poll)
    {
        querying = samples = bad_sample = DM5_PositionValid = 0U;
        return 0U;
    }
    if (samples && now - sample_tick >= POSITION_MAX_AGE_MS)
        samples = 0U;
    if (fresh && now - request_tick < QUERY_PERIOD_MS)
    {
        float p;
        memcpy(&p, &bits, sizeof(p));
        uint32_t dt = now - sample_tick;
        /* Reject wraps, resets, and changes too fast for the configured drive. */
        if (!isfinite(p) || (samples && fabsf(p - shaft) > 0.06f + 0.030f * (float)dt))
        {
            DM5_PositionRejects++;
            samples = 0U;
            bad_sample = 1U;
        }
        else
        {
            shaft = p;
            sample_tick = now;
            DM5_PositionReplies++;
            if (samples < 2U) samples++;
        }
    }
    if (!querying || now - request_tick >= QUERY_PERIOD_MS)
    {
        can_msg_t query = {.port = CAN1_PORT, .id = 0x7FFU, .len = FDCAN_DLC_BYTES_4,
                           .data = {5U, 0U, 0x33U, 0x50U}};
        querying = 1U;
        request_tick = now;
        waiting = 1U;
        if (can_msg_send_classical(&query) != CAN_OK) waiting = 0U;
    }
    DM5_PositionValid = !bad_sample && samples >= 2U;
    return DM5_PositionValid;
}

uint8_t Tone_Selector_Fresh(uint32_t now)
{
    return DM5_PositionValid && sample_tick == now;
}

uint8_t Tone_Selector_PositionOK(void)
{
    return DM5_PositionValid && fabsf(target - shaft) <= STEP_RAD + 0.10f;
}

uint8_t Tone_Selector_Start(uint8_t reverse, uint32_t now)
{
    float position = shaft;
    float step = reverse ? -STEP_RAD : STEP_RAD;
    float next = position + step;
    if (!DM5_PositionValid || !isfinite(next) ||
        fabsf((next - position) - step) > 0.001f)
        return 0U;
    target = next;
    reversing = reverse;
    best_error = STEP_RAD;
    still_position = position;
    started = progress_tick = still_since = now;
    deadline = reverse ? REVERSE_TIMEOUT_MS : FORWARD_TIMEOUT_MS;
    return 1U;
}

uint8_t Tone_Selector_Reached(uint32_t now)
{
    if (!reversing && target > Tone_Selector_Motor.tmp.PMAX &&
        shaft <= Tone_Selector_Motor.tmp.PMAX) return 0U;
    return now - started <= deadline &&
           fabsf(shaft - target) <= POSITION_TOLERANCE_RAD &&
           fabsf(Tone_Selector_Motor.motor_msg.motor_speed) <= 0.35f;
}

uint8_t Tone_Selector_Timeout(uint32_t now)
{
    uint32_t elapsed = now - started;
    if (reversing) return elapsed >= deadline;

    float position = shaft;
    float error = fabsf(target - position);
    if (best_error - error >= MIN_PROGRESS_RAD)
    {
        best_error = error;
        progress_tick = now;
    }
    if (fabsf(position - still_position) >= MIN_PROGRESS_RAD ||
        fabsf(Tone_Selector_Motor.motor_msg.motor_speed) > STALL_SPEED_RAD_S)
    {
        still_position = position;
        still_since = now;
    }
    return elapsed >= deadline ||
           (elapsed >= FORWARD_CHECK_MS && now - progress_tick >= NO_PROGRESS_MS);
}

/* Called before stopping and throughout re-arm. Any drift cancels reversal. */
uint8_t Tone_Selector_CanReverse(uint32_t now, uint32_t feedback_tick)
{
    float position = shaft;
    float gap = target - position;
    /* A drive clamped at the old limit must never cause a reverse stroke. */
    float range = Tone_Selector_Motor.tmp.PMAX;
    if ((target > range && position <= range + POSITION_TOLERANCE_RAD) ||
        fabsf(fabsf(position) - range) <= POSITION_TOLERANCE_RAD) return 0U;
    return !reversing && now - still_since >= NO_PROGRESS_MS &&
           now - progress_tick >= NO_PROGRESS_MS &&
           now - feedback_tick <= REVERSE_MAX_SAMPLE_AGE_MS &&
           gap > REVERSE_MIN_GAP_RAD && gap <= STEP_RAD + POSITION_TOLERANCE_RAD &&
           fabsf(position - still_position) < MIN_PROGRESS_RAD &&
           fabsf(Tone_Selector_Motor.motor_msg.motor_speed) <= STALL_SPEED_RAD_S;
}

can_status_t Tone_Selector_Send(void)
{
    /* 方向由绝对位置决定，速度上限始终为正值。 */
    const float travel_ms = reversing ? REVERSE_TRAVEL_MS : FORWARD_TRAVEL_MS;
    return PosSpeed_CtrlMotorDM(&Tone_Selector_Motor, target, STEP_RAD * 1000.0f / travel_ms);
}
