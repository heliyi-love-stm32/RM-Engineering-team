#ifndef __CAN_API_H__
#define __CAN_API_H__

#include "main.h"
#include "FreeRTOS.h"
#include "list.h"

#include "can_struct.h"



#define CAN_MSG_Get_PORT(msg) ((msg)->port)
#define CAN_MSG_Get_ID(msg) ((msg)->id)
#define CAN_MSG_Get_DATA(msg) ((msg)->*data)
#define CAN_MSG_Get_LEN(msg) ((msg)->len)
#define CAN_MSG_Get_RTR(msg) ((msg)->rtr)
// 初始化CAN系统的函数
void can_sys_init(void);

// 根据CAN端口查找相应的消息列表(可以不用)
List_t *can_msg_find_list(can_port_t port);
// 在给定的消息列表中查找特定ID的消息项
can_msg_t *can_msg_find_item(List_t *can_msg_list, uint32_t id);
// 向消息列表中添加消息项
can_status_t can_msg_add_item(can_msg_t *msg);
// 从消息列表中删除指定ID的消息项
can_status_t can_msg_del_item(can_port_t port, uint32_t id);

/* 每个端口独立锁存故障，只有任务层给出安全许可后才能解除。 */
#define CAN_FAULT_BUS_OFF       (1U << 0)
#define CAN_FAULT_ERROR_PASSIVE (1U << 1)
#define CAN_FAULT_CONTROLLER    (1U << 2)

typedef struct
{
    uint32_t tx_enqueued;     // 仅表示 HAL 入队，电机执行结果由反馈确认
    uint32_t tx_failed;       // 包含 tx_blocked
    uint32_t tx_blocked;
    uint32_t last_hal_status; // 最近一次实际入队调用的 HAL_StatusTypeDef
    uint32_t last_hal_error;
    can_status_t last_tx_status;
    uint32_t tx_free;
    uint32_t tx_error_count;
    uint32_t rx_error_count;
    uint32_t last_error_code;
    uint32_t bus_off;
    uint32_t error_passive;
    uint32_t warning;
    uint32_t fault_flags;
    uint32_t fault_count;
    uint32_t recovery_attempts;
    uint32_t recovery_count;
} can_bus_diagnostics_t;

extern volatile can_bus_diagnostics_t Can_Bus_Diagnostics[3];
extern volatile uint32_t Can_Invalid_Tx_Count; // 空指针或无效端口，无法归入单个总线
uint8_t Can_Bus_Healthy(can_port_t port);
void Can_Bus_Service(can_port_t port, uint8_t allow_recovery);

/* CAN_OK 表示已入队。自动重传关闭，周期重发由控制任务决定。 */
can_status_t can_msg_send_classical(can_msg_t *msg);
/* 仅供电机驱动发送失能、全零电流。BusOff 时连停车帧也不缓存。 */
can_status_t can_msg_send_stop(can_msg_t *msg);

// 发送扩展CAN消息
can_status_t can_msg_send_extended(can_msg_t *msg);

// 发送fdCAN消息
can_status_t can_msg_send_fd(can_msg_t *msg);

#endif /* __CAN_API_H__ */
