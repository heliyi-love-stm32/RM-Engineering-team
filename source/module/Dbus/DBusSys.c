/**
 * @file DBusSys.c
 * @brief DBUS 遥控器接收和数据解析实现。
 */
#include "DBusSys.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "daemon.h"
#include <string.h>
#include <stdlib.h>

rc_info_t remoter;
static DaemonInstance *rc_daemon;

// 留出额外容量以区分 IDLE 分隔的完整帧和超长数据。
static uint8_t rx_buffer[DBUS_BUFF_SIZE * 2U];
static uart_msg_t rx_msg = { .huart = &huart5, .pBuffer = rx_buffer, .Len = sizeof(rx_buffer) };
static uart_rx_t dbus_rx = { .rx_msg = &rx_msg };

typedef struct {
    uint8_t data[DBUS_BUFF_SIZE];
    uint32_t rx_ms;
} DBus_Frame_s;

static DBus_Frame_s pending;
static volatile bool frame_ready;

/** @brief UART5 中断只记录完整帧和接收时间，解析放到 Remoter 任务。 */
static void DBusReceive(uint8_t *data, uint32_t size)
{
    if (size == DBUS_BUFF_SIZE) {
        pending.rx_ms = HAL_GetTick();
        memcpy(pending.data, data, sizeof(pending.data));
        frame_ready = true;
    }
}

static void RCLostCallback(void *owner)
{
    memset(owner, 0, sizeof(rc_info_t));
}

void DBus_Init(void)
{
    const Daemon_Init_Config_s config = {
        .timeout_ms = DBUS_TIMEOUT_MS,
        .callback = RCLostCallback,
        .owner_id = &remoter,
    };
    if (rc_daemon == NULL) {
        rc_daemon = DaemonRegister(&config);
    }
    if (rc_daemon != NULL && uart_rx_hook_reg(&dbus_rx, DBusReceive) == UART_OK) {
        uart_rx_init(&dbus_rx);
    }
}

bool DBusGetSnapshot(rc_info_t *snapshot)
{
    if (snapshot == NULL) {
        return false;
    }

    taskENTER_CRITICAL();
    bool online = DaemonIsOnline(rc_daemon, HAL_GetTick());
    *snapshot = online ? remoter : (rc_info_t){0};
    taskEXIT_CRITICAL();
    return online;
}

void DBus_Refresh(void)
{
    DBus_Frame_s frame;
    // UART5 的中断优先级为 5，FreeRTOS 临界区覆盖拷贝及重新挂接。
    taskENTER_CRITICAL();
    bool received = frame_ready;
    if (received) {
        frame = pending;
        frame_ready = false;
    }
    // HAL 接收挂接失败时重试，不打断正在接收的数据。
    if (uart5_msg == &dbus_rx && huart5.RxState == HAL_UART_STATE_READY) {
        HAL_UARTEx_ReceiveToIdle_IT(&huart5, rx_buffer, sizeof(rx_buffer));
    }
    taskEXIT_CRITICAL();

    DaemonTask(HAL_GetTick());
    if (!received) {
        return;
    }

    rc_info_t decoded = {0};
    get_dr16_data(&decoded, frame.data);
    // 解码器对任一摇杆越界的帧清零。两个拨杆都必须是 1、2 或 3。
    if (decoded.sw1 == 0U || decoded.sw2 == 0U) {
        return;
    }

    taskENTER_CRITICAL();
    if ((uint32_t)(HAL_GetTick() - frame.rx_ms) < DBUS_TIMEOUT_MS) {
        remoter = decoded;
        DaemonReload(rc_daemon, frame.rx_ms);
    }
    taskEXIT_CRITICAL();
}

/**
 * @brief  解析DBus_msg的接收缓冲区数据，更新遥控器数据
 * 
 * */
void get_dr16_data(rc_info_t *rc, uint8_t buff[])
{
  // satori：这里完成的是数据的分离和拼接，减去1024是为了让数据的中间值变为0
  rc->ch1 = (buff[0] | buff[1] << 8) & 0x07FF;
  rc->ch1 -= 1024;
  rc->ch2 = (buff[1] >> 3 | buff[2] << 5) & 0x07FF;
  rc->ch2 -= 1024;
  rc->ch3 = (buff[2] >> 6 | buff[3] << 2 | buff[4] << 10) & 0x07FF;
  rc->ch3 -= 1024;
  rc->ch4 = (buff[4] >> 1 | buff[5] << 7) & 0x07FF;
  rc->ch4 -= 1024;

  // satori:防止数据零漂，设置正负5的死区
  /* prevent remote control zero deviation */
  if (rc->ch1 <= 5 && rc->ch1 >= -5)
    rc->ch1 = 0;
  if (rc->ch2 <= 5 && rc->ch2 >= -5)
    rc->ch2 = 0;
  if (rc->ch3 <= 5 && rc->ch3 >= -5)
    rc->ch3 = 0;
  if (rc->ch4 <= 5 && rc->ch4 >= -5)
    rc->ch4 = 0;

  rc->sw1 = ((buff[5] >> 4) & 0x000C) >> 2;
  rc->sw2 = (buff[5] >> 4) & 0x0003;

  // satori:防止数据溢出
  if ((abs(rc->ch1) > 660) ||
      (abs(rc->ch2) > 660) ||
      (abs(rc->ch3) > 660) ||
      (abs(rc->ch4) > 660))
  {
    memset(rc, 0, sizeof(rc_info_t));
    return;
  }

  rc->keyboard.mouse_x = buff[6] | (buff[7] << 8); // x axis
  rc->keyboard.mouse_y = buff[8] | (buff[9] << 8);
  rc->keyboard.mouse_z = buff[10] | (buff[11] << 8);

  rc->keyboard.left_button_down = buff[12];
  rc->keyboard.right_button_down = buff[13];

  rc->keyboard.key_code.key_code = buff[14] | buff[15] << 8; // key borad code
  rc->wheel = (buff[16] | buff[17] << 8) - 1024;
}
