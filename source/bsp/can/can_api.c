#include "can_struct.h"
#include "can_api.h"
#include "can_bsp.h"
#include "fdcan.h"
#include "string.h"
#include "stdio.h"
#include "FreeRTOS.h"

// 定义三个CAN接收消息列表，分别对应CAN1, CAN2, CAN3端口
List_t can1_rx_msg_list;
List_t can2_rx_msg_list;
List_t can3_rx_msg_list;

/**
 * @brief CAN通讯初始化。
 * 
 * 初始化三个CAN端口（CAN1、CAN2、CAN3）的接收消息列表，并调用底层硬件初始化函数完成CAN模块的初始化。
 */
void can_sys_init(void)
{
    vListInitialise(&can1_rx_msg_list);  // 初始化CAN1接收消息列表
    vListInitialise(&can2_rx_msg_list);  // 初始化CAN2接收消息列表
    vListInitialise(&can3_rx_msg_list);  // 初始化CAN3接收消息列表
    can_bsp_init();                      // 调用底层硬件初始化函数
}

/**
 * @brief 根据CAN端口返回对应的接收消息列表指针。
 * 
 * 根据指定的CAN端口（CAN1_PORT、CAN2_PORT、CAN3_PORT），返回对应的接收消息列表指针。
 * 如果端口无效，默认返回CAN1的接收消息列表指针。
 * 
 * @param port 指定的CAN端口。
 * @return List_t* 返回对应端口的接收消息列表指针。
 */
List_t *can_msg_find_list(can_port_t port)
{
    switch (port)
    {
    case CAN1_PORT:
        return &can1_rx_msg_list;  // 返回CAN1接收消息列表指针
    case CAN2_PORT:
        return &can2_rx_msg_list;  // 返回CAN2接收消息列表指针
    case CAN3_PORT:
        return &can3_rx_msg_list;  // 返回CAN3接收消息列表指针
    default:
        return &can1_rx_msg_list;  // 默认返回CAN1接收消息列表指针
    }
}

/**
 * @brief 在指定的CAN消息列表中查找具有特定ID的消息项。
 * 
 * 遍历指定的CAN消息列表，查找具有指定ID的消息项。如果找到匹配的消息项，则返回该消息项的指针；否则返回NULL。
 * 
 * @param can_msg_list 指定的CAN消息列表。
 * @param id 要查找的消息ID。
 * @return can_msg_t* 返回匹配的消息项指针，未找到则返回NULL。
 */
can_msg_t *can_msg_find_item(List_t *can_msg_list, uint32_t id)
{
    ListItem_t *item = listGET_HEAD_ENTRY(can_msg_list);  // 获取列表头项
    while (item != listGET_END_MARKER(can_msg_list))       // 遍历列表直到结束标记
    {
        can_msg_t *msg = listGET_LIST_ITEM_OWNER(item);   // 获取当前项的所有者消息
        if (msg->id == id)
        {
            return msg;  // 找到匹配ID的消息项并返回
        }
        item = listGET_NEXT(item);  // 移动到下一项
    }
    return NULL;  // 未找到匹配消息项，返回NULL
}

/**
 * @brief 向CAN消息列表中添加一个新的消息项。
 * 
 * 检查消息是否已存在于对应的CAN消息列表中。如果不存在，则分配内存为新的消息项，并将其插入到对应的CAN消息列表中。
 * 如果消息已存在或内存分配失败，则返回相应的错误状态。
 * 
 * @param msg 要添加的消息项。
 * @return can_status_t 返回操作状态，成功返回CAN_OK，失败返回相应的错误码。
 */
can_status_t can_msg_add_item(can_msg_t *msg)
{
    if (msg == NULL)
        return CAN_MSG_ERROR;  // 如果消息指针为空，返回错误状态

    // 检查消息是否已经存在于对应的CAN消息列表中
    if (can_msg_find_item(can_msg_find_list(msg->port), msg->id) != NULL)
        return CAN_MSG_REPEAT;  // 如果消息已存在，返回重复添加的消息状态

    // 分配内存为新的ListItem_t结构
    ListItem_t *can_item = pvPortMalloc(sizeof(ListItem_t));

    if (can_item == NULL)
        return CAN_Reg_ERROR;  // 如果内存分配失败，返回内存分配错误状态

    vListInitialiseItem(can_item);            // 初始化新ListItem_t项
    listSET_LIST_ITEM_VALUE(can_item, msg->id); // 设置ListItem_t项的值为消息ID
    listSET_LIST_ITEM_OWNER(can_item, msg);     // 设置ListItem_t项的所有者为消息结构指针

    switch (msg->port)
    {
    case CAN1_PORT:
        vListInsert(&can1_rx_msg_list, can_item);  // 将新项插入到CAN1接收消息列表中
        break;
    case CAN2_PORT:
        vListInsert(&can2_rx_msg_list, can_item);  // 将新项插入到CAN2接收消息列表中
        break;
    case CAN3_PORT:
        vListInsert(&can3_rx_msg_list, can_item);  // 将新项插入到CAN3接收消息列表中
        break;
    default:
        vPortFree(can_item);  // 如果端口未知，释放已分配的内存
        return CAN_PORT_ERROR;  // 返回端口错误状态
    }
    return CAN_OK;  // 成功添加消息项，返回OK状态
}

/**
 * @brief 根据CAN端口和消息ID从接收消息列表中删除消息项。
 * 
 * 遍历指定CAN端口的接收消息列表，查找具有指定ID的消息项。如果找到匹配的消息项，则从列表中移除并释放其占用的内存。
 * 如果未找到匹配的消息项，则返回消息未找到状态。
 * 
 * @param port 指定的CAN端口。
 * @param id 要删除的消息ID。
 * @return can_status_t 返回操作状态，成功返回CAN_OK，失败返回相应的错误码。
 */
can_status_t can_msg_del_item(can_port_t port, uint32_t id)
{
    ListItem_t *item = listGET_HEAD_ENTRY(can_msg_find_list(port));  // 获取对应端口的列表头项
    const ListItem_t *end = listGET_END_MARKER(can_msg_find_list(port));  // 获取对应端口的列表结束标记
    while (item != end)
    {
        can_msg_t *msg = listGET_LIST_ITEM_OWNER(item);  // 获取当前项的所有者消息
        if (msg->id == id)
        {
            uxListRemove(item);  // 从列表中移除该项
            vPortFree(item);     // 释放ListItem_t项所占用的内存
            return CAN_OK;       // 成功删除消息项，返回OK状态
        }
        item = listGET_NEXT(item);  // 移动到下一项
    }
    return CAN_MSG_NOT_FOUND;  // 未找到匹配消息项，返回消息未找到状态
}

/* 总线诊断和电机收发都在同一个控制任务中执行。 */
#define CAN_RECOVERY_RETRY_MS 100U
#define CAN_RECOVERY_STABLE_MS 20U

typedef struct
{
    uint32_t last_attempt;
    uint32_t normal_since;
    uint8_t checking;
} can_recovery_t;

static FDCAN_HandleTypeDef *const can_handle[] = {&hfdcan1, &hfdcan2, &hfdcan3};
static can_recovery_t recovery[3];
volatile can_bus_diagnostics_t Can_Bus_Diagnostics[3];
volatile uint32_t Can_Invalid_Tx_Count;

/* 发送前也检查一次状态，以免在两个任务周期之间向已离线的 FIFO 继续积压指令。 */
static uint32_t Can_Bus_Sample(can_port_t port)
{
    FDCAN_HandleTypeDef *bus = can_handle[port];
    volatile can_bus_diagnostics_t *diag = &Can_Bus_Diagnostics[port];
    FDCAN_ProtocolStatusTypeDef status;
    uint32_t fault = 0U;

    if ((HAL_FDCAN_GetState(bus) != HAL_FDCAN_STATE_BUSY) ||
        !__HAL_FDCAN_GET_IT_SOURCE(bus, FDCAN_IT_RX_FIFO0_NEW_MESSAGE) ||
        (HAL_FDCAN_GetProtocolStatus(bus, &status) != HAL_OK))
    {
        fault = CAN_FAULT_CONTROLLER;
    }
    else
    {
        diag->bus_off = status.BusOff;
        diag->error_passive = status.ErrorPassive;
        diag->warning = status.Warning;
        /* 读取 PSR 会复位 LEC，保留上次有效结果供 Watch 查看。 */
        if (status.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE)
            diag->last_error_code = status.LastErrorCode;
        if (status.BusOff)
            fault |= CAN_FAULT_BUS_OFF;
        if (status.ErrorPassive)
            fault |= CAN_FAULT_ERROR_PASSIVE;
    }

    if (fault != 0U)
    {
        if (diag->fault_flags == 0U)
        {
            diag->fault_count++;
            recovery[port].last_attempt = HAL_GetTick();
            /* 取消故障前积压的运动指令，之后只允许停车帧。 */
            if ((HAL_FDCAN_GetState(bus) == HAL_FDCAN_STATE_BUSY) &&
                (HAL_FDCAN_AbortTxRequest(bus, UINT32_MAX) != HAL_OK))
            {
                diag->last_hal_error = HAL_FDCAN_GetError(bus);
                fault |= CAN_FAULT_CONTROLLER;
            }
        }
        recovery[port].checking = 0U;
        diag->fault_flags |= fault;
    }
    return fault;
}

uint8_t Can_Bus_Healthy(can_port_t port)
{
    return ((unsigned)port <= CAN3_PORT) && (Can_Bus_Diagnostics[port].fault_flags == 0U);
}

/* HAL Stop 进入 INIT/CCE 清空旧请求，重启前再次检查待发送位。 */
static HAL_StatusTypeDef Can_Bus_Restart(FDCAN_HandleTypeDef *bus)
{
    if ((HAL_FDCAN_GetState(bus) == HAL_FDCAN_STATE_BUSY) &&
        (HAL_FDCAN_Stop(bus) != HAL_OK))
        return HAL_ERROR;

    if ((HAL_FDCAN_GetState(bus) != HAL_FDCAN_STATE_READY) ||
        HAL_FDCAN_IsTxBufferMessagePending(bus, UINT32_MAX) ||
        (HAL_FDCAN_ActivateNotification(bus, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK))
        return HAL_ERROR;

    return HAL_FDCAN_Start(bus);
}

void Can_Bus_Service(can_port_t port, uint8_t allow_recovery)
{
    if ((unsigned)port > CAN3_PORT)
        return;

    FDCAN_HandleTypeDef *bus = can_handle[port];
    volatile can_bus_diagnostics_t *diag = &Can_Bus_Diagnostics[port];
    can_recovery_t *state = &recovery[port];
    uint32_t now = HAL_GetTick();
    uint32_t fault = Can_Bus_Sample(port);
    FDCAN_ErrorCountersTypeDef counters;
    diag->tx_free = HAL_FDCAN_GetTxFifoFreeLevel(bus);
    if (HAL_FDCAN_GetErrorCounters(bus, &counters) == HAL_OK)
    {
        diag->tx_error_count = counters.TxErrorCnt;
        diag->rx_error_count = counters.RxErrorCnt;
    }

    if ((diag->fault_flags == 0U) || !allow_recovery)
    {
        state->checking = 0U;
        return;
    }
    if (fault != 0U)
    {
        /* ErrorPassive 时保持接收并允许重发停车帧，使错误计数自然回落。 */
        if (((fault & (CAN_FAULT_BUS_OFF | CAN_FAULT_CONTROLLER)) != 0U) &&
            ((now - state->last_attempt) >= CAN_RECOVERY_RETRY_MS))
        {
            state->last_attempt = now;
            diag->recovery_attempts++;
            if (Can_Bus_Restart(bus) != HAL_OK)
            {
                diag->fault_flags |= CAN_FAULT_CONTROLLER;
                diag->last_hal_error = HAL_FDCAN_GetError(bus);
            }
        }
        return;
    }

    /* HAL_Start 成功并不代表已恢复。安全许可和正常状态均须连续保持。 */
    if (!state->checking)
    {
        state->normal_since = now;
        state->checking = 1U;
    }
    else if ((now - state->normal_since) >= CAN_RECOVERY_STABLE_MS)
    {
        diag->fault_flags = 0U;
        diag->recovery_count++;
        state->checking = 0U;
    }
}

typedef enum
{
    CAN_SEND_STANDARD,
    CAN_SEND_STOP,
    CAN_SEND_EXTENDED,
    CAN_SEND_FD
} can_send_kind_t;

/* 所有调用共用这一处统计。HAL 成功表示已排入硬件 FIFO，不能据此判断电机已停。 */
static can_status_t Can_Send(can_msg_t *msg, can_send_kind_t kind)
{
    if ((msg == NULL) || (msg->port > CAN3_PORT))
    {
        Can_Invalid_Tx_Count++;
        return (msg == NULL) ? CAN_MSG_ERROR : CAN_PORT_ERROR;
    }

    can_port_t port = (can_port_t)msg->port;
    FDCAN_HandleTypeDef *bus = can_handle[port];
    volatile can_bus_diagnostics_t *diag = &Can_Bus_Diagnostics[port];
    can_status_t result = CAN_OK;
    uint32_t fault = Can_Bus_Sample(port);
    if ((msg->len > sizeof(msg->data)) ||
        (msg->id > ((kind == CAN_SEND_EXTENDED) ? 0x1FFFFFFFU : 0x7FFU)))
    {
        result = CAN_MSG_ERROR;
    }
    else if (((fault & (CAN_FAULT_BUS_OFF | CAN_FAULT_CONTROLLER)) != 0U) ||
             ((kind != CAN_SEND_STOP) && !Can_Bus_Healthy(port)))
    {
        diag->tx_blocked++;
        result = CAN_BUS_FAULT;
    }
    else
    {
        HAL_StatusTypeDef status;
        if (kind == CAN_SEND_EXTENDED)
            status = fdcanx_send_data_ext(bus, msg->id, msg->data, msg->len);
        else if (kind == CAN_SEND_FD)
            status = fdcanx_send_data_fd(bus, msg->id, msg->data, msg->len);
        else
            status = fdcanx_send_data(bus, msg->id, msg->data, msg->len);

        diag->last_hal_status = status;
        if (status != HAL_OK)
        {
            diag->last_hal_error = HAL_FDCAN_GetError(bus);
            switch (status)
            {
            case HAL_BUSY:    result = CAN_TX_BUSY;    break;
            case HAL_TIMEOUT: result = CAN_TX_TIMEOUT; break;
            case HAL_ERROR:
                /* STM32H7 HAL uses HAL_ERROR for a full TX FIFO. Keep all other errors fatal. */
                result = diag->last_hal_error == HAL_FDCAN_ERROR_FIFO_FULL ?
                         CAN_TX_BUSY : CAN_TX_ERROR;
                break;
            default:          result = CAN_TX_ERROR;   break;
            }
        }
    }

    diag->last_tx_status = result;
    if (result == CAN_OK)
        diag->tx_enqueued++;
    else
        diag->tx_failed++;
    return result;
}

can_status_t can_msg_send_classical(can_msg_t *msg)
{
    return Can_Send(msg, CAN_SEND_STANDARD);
}

can_status_t can_msg_send_stop(can_msg_t *msg)
{
    return Can_Send(msg, CAN_SEND_STOP);
}

can_status_t can_msg_send_extended(can_msg_t *msg)
{
    return Can_Send(msg, CAN_SEND_EXTENDED);
}

can_status_t can_msg_send_fd(can_msg_t *msg)
{
    return Can_Send(msg, CAN_SEND_FD);
}
