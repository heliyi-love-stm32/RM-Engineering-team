#ifndef REMOTE_GROUP_H
#define REMOTE_GROUP_H

#include <stdint.h>

/* CAN1 的 1～4 号独立工作。此项只表示 CAN1 的 5 号是否实际安装。 */
#ifndef REMOTE_DM5_INSTALLED
#define REMOTE_DM5_INSTALLED 1
#endif
#if REMOTE_DM5_INSTALLED != 0 && REMOTE_DM5_INSTALLED != 1
#error "REMOTE_DM5_INSTALLED must be 0 or 1"
#endif
#define GROUP_DM5_ABSENT 0xFFU

typedef enum
{
    GROUP_IDLE,
    GROUP_STARTING,
    GROUP_READY,
    GROUP_MANUAL_REARM,
    GROUP_FORWARD,
    GROUP_FAULT_STOPPING,
    GROUP_FAULT_REARM,
    GROUP_FAULT_REVERSE,
    GROUP_SELECTOR_FAULT,
    GROUP_FAULT,
    GROUP_LOCKED,
    GROUP_WHEELS_ONLY_READY
} group_state_t;

typedef enum
{
    GROUP_NO_FAULT,
    GROUP_REMOTE_LOST,
    GROUP_BUS_FAULT,
    GROUP_WHEEL_FAULT,
    GROUP_DM5_FAULT,
    GROUP_POSITION_LIMIT,
    GROUP_FORWARD_TIMEOUT,
    GROUP_REVERSE_TIMEOUT,
    GROUP_RECOVERY_TIMEOUT,
    GROUP_TX_FAULT
} group_fault_t;

extern volatile group_state_t Group_State;
extern volatile group_fault_t Group_Fault;
extern volatile uint8_t Brush_RelayOn;
extern volatile uint8_t Group_WheelsRunning;
extern volatile uint8_t Group_WheelFault, Group_Failures, Group_DM5State, Group_WheelsStopped;

typedef enum
{
    BRUSH_NONE, BRUSH_START, BRUSH_STOP, BRUSH_BUS_FAULT,
    BRUSH_FEEDBACK_LOST, BRUSH_PROTECTION, BRUSH_NOT_STOPPED, BRUSH_SEND_FAILED,
    BRUSH_POWER_ON, BRUSH_POWER_OFF
} brush_result_t;

/* 每个确认的上拨只记录一次，包括未能启动的请求。 */
typedef struct
{
    uint32_t edges, tick, result, can_flags, wheel_fault;
} brush_command_t;
extern volatile brush_command_t Brush_Command;

void Remote_Group_Init(void);
void Remote_Group_Step(uint8_t sw, uint8_t raw_sw, uint32_t now);
#endif
