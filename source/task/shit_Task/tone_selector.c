#include "tone_selector.h"
#include <math.h>

#define STEP_RAD 1.04719755f
#define TRAVEL_MS 250U
#define FORWARD_TIMEOUT_MS 500U
#define REVERSE_TIMEOUT_MS 250U
#define POSITION_TOLERANCE_RAD 0.015f /* About 0.86 deg, unchanged deadlines. */

static float target;
static uint32_t started;
static uint32_t deadline;

uint8_t Tone_Selector_Start(uint8_t reverse, uint32_t now)
{
    float position = Tone_Selector_Motor.motor_msg.motor_angle;
    target = position + (reverse ? -STEP_RAD : STEP_RAD);
    /* 余量不足一格时拒绝整步，不能把触及量程误判为完成 60°。 */
    if (!isfinite(target) || fabsf(target) > Tone_Selector_Motor.tmp.PMAX)
        return 0U;
    started = now;
    deadline = reverse ? REVERSE_TIMEOUT_MS : FORWARD_TIMEOUT_MS;
    return 1U;
}

uint8_t Tone_Selector_Reached(uint32_t now)
{
    return now - started <= deadline &&
           fabsf(Tone_Selector_Motor.motor_msg.motor_angle - target) <= POSITION_TOLERANCE_RAD;
}

uint8_t Tone_Selector_Timeout(uint32_t now)
{
    return now - started >= deadline;
}

can_status_t Tone_Selector_Send(void)
{
    /* 方向由绝对位置决定，速度上限始终为正值。 */
    return PosSpeed_CtrlMotorDM(&Tone_Selector_Motor, target, STEP_RAD * 1000.0f / TRAVEL_MS);
}
