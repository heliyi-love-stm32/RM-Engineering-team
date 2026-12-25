#ifndef REMOTE_GROUP_H
#define REMOTE_GROUP_H

#include <stdint.h>

/* 台架只接 CAN1 的两台 3508 时置 1。恢复整机前置 0 并重新编译。 */
#ifndef REMOTE_3508_TEST_ONLY
#define REMOTE_3508_TEST_ONLY 1
#endif
#if REMOTE_3508_TEST_ONLY != 0 && REMOTE_3508_TEST_ONLY != 1
#error "REMOTE_3508_TEST_ONLY must be 0 or 1"
#endif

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
extern volatile uint8_t Group_WheelsRunning;
extern volatile uint8_t Group_WheelFault, Group_Failures, Group_DM5State, Group_WheelsStopped;

void Remote_Group_Init(void);
void Remote_Group_Step(uint8_t sw, uint8_t raw_sw, uint32_t now);
#endif
