#include "DBusSys.h"
#include "usart.h"
#include <stdlib.h>
#include <string.h>

#define DBUS_ONLINE_MS 100U
#define DBUS_CONFIRM_FRAMES 3U
/* 长间隔不跨帧累计拨杆确认次数。 */
#define DBUS_CONFIRM_GAP_MS 30U

rc_info_t remoter;
static uart_rx_t DBus_msg;
static uart_msg_t Dbus_rx_msg;
/* 接收容量大于帧长，正常的 18 字节包必须由 IDLE 结束，不能靠收满分帧。 */
static uint8_t Dbus_rx_buff[2U * DBUS_BUFF_SIZE];

/* 中断向任务只交付最新的完整帧和实际接收时刻。 */
static uint8_t dbus_rx_frame[DBUS_BUFF_SIZE];
static uint32_t dbus_rx_tick;
static volatile uint8_t dbus_pending;
static volatile uint8_t dbus_fault;

static uint32_t dbus_last_valid_tick;
static uint32_t dbus_last_confirmed_tick;
static uint8_t confirmed_this_step;
volatile uint32_t DBus_Debug_Accepted, DBus_Debug_Invalid, DBus_Debug_Stale;
volatile uint32_t DBus_Debug_RxFaults, DBus_Debug_Unconfirmed;
volatile uint16_t DBus_Debug_RawWheel;
static uint8_t switch_candidate;
static uint8_t switch_count;
static uint8_t stable_switch;
static uint8_t centered_count;

static void dbus_rx_callback(uint8_t *data, uint32_t size)
{
  /* UART 错误、启动半包或异常长度均丢弃，绝不拼接相邻空闲段。 */
  if ((data == NULL) || (size != DBUS_BUFF_SIZE))
  {
    DBus_Debug_RxFaults++;
    dbus_pending = 0U;
    dbus_fault = 1U;
    return;
  }

  if (dbus_pending != 0U)
  {
    DBus_Debug_RxFaults++;
    /* 任务未消费旧帧，不能假设漏读期间拨杆连续一致。 */
    dbus_fault = 1U;
  }
  memcpy(dbus_rx_frame, data, DBUS_BUFF_SIZE);
  dbus_rx_tick = HAL_GetTick();
  dbus_pending = 1U;
}

static void dbus_reset_link(void)
{
  confirmed_this_step = 0U;
  switch_candidate = 0U;
  switch_count = 0U;
  stable_switch = 0U;
  centered_count = 0U;
  memset(&remoter, 0, sizeof(remoter));
}

uint8_t DBus_Init(void)
{
  dbus_pending = 0U;
  dbus_fault = 0U;
  dbus_last_valid_tick = 0U;
  dbus_reset_link();

  DBus_msg.rx_msg = &Dbus_rx_msg;
  Dbus_rx_msg.pBuffer = Dbus_rx_buff;
  Dbus_rx_msg.huart = &huart5;
  Dbus_rx_msg.Len = sizeof(Dbus_rx_buff);
  if (uart_rx_hook_reg(&DBus_msg, dbus_rx_callback) != UART_OK)
  {
    return 0U;
  }
  /* 首次启动忙或失败时仍调度停机逻辑，离线重试，不能卡在 Error_Handler。 */
  uart_status_t status = uart_rx_init(&DBus_msg);
  return status == UART_OK || status == UART_RX_PENDING;
}

void DBus_Refresh(void)
{
  uint8_t frame[DBUS_BUFF_SIZE];
  confirmed_this_step = 0U;
  uart5_rx_service();
  uint32_t interrupt_state = __get_PRIMASK();
  __disable_irq();
  uint8_t pending = dbus_pending;
  uint8_t fault = dbus_fault;
  uint32_t received = dbus_rx_tick;
  if (pending != 0U)
  {
    memcpy(frame, dbus_rx_frame, sizeof(frame));
  }
  dbus_pending = 0U;
  dbus_fault = 0U;
  __set_PRIMASK(interrupt_state);

  uint32_t now = HAL_GetTick();
  /* 连续合法但始终无法确认的拨杆帧，不得无限续期上一个稳定档。 */
  if (stable_switch && now - dbus_last_confirmed_tick > DBUS_ONLINE_MS)
  {
    DBus_Debug_Unconfirmed++;
    dbus_reset_link();
  }
  if (fault || (switch_count && now - dbus_last_valid_tick > DBUS_ONLINE_MS))
  {
    dbus_reset_link();
  }
  if (!pending)
  {
    return;
  }
  /* 断连宽限期只用于维持在线状态，不接受积压的旧指令。 */
  if (now - received > DBUS_CONFIRM_GAP_MS)
  {
    DBus_Debug_Stale++;
    dbus_reset_link();
    return;
  }

  rc_info_t sample = {0};
  DBus_Debug_RawWheel = (uint16_t)(frame[16] | (frame[17] << 8));
  get_dr16_data(&sample, frame);
  if (sample.sw1 == 0U)
  {
    DBus_Debug_Invalid++;
    dbus_reset_link();
    return;
  }
  DBus_Debug_Accepted++;

  /* 仅不同的有效帧才能累加。切换确认中保留原档，避免短暂抖动产生边沿。 */
  if ((received - dbus_last_valid_tick) > DBUS_CONFIRM_GAP_MS)
  {
    switch_count = 0U;
    centered_count = 0U;
  }
  if (sample.sw1 != switch_candidate)
  {
    switch_candidate = sample.sw1;
    switch_count = 0U;
  }
  dbus_last_valid_tick = received;
  if (switch_count < DBUS_CONFIRM_FRAMES)
  {
    ++switch_count;
  }
  if (switch_count >= DBUS_CONFIRM_FRAMES)
  {
    stable_switch = switch_candidate;
    dbus_last_confirmed_tick = received;
    confirmed_this_step = 1U;
  }
  if ((abs(sample.ch1) > DBUS_STICK_DEADZONE) || (abs(sample.ch2) > DBUS_STICK_DEADZONE))
  {
    centered_count = 0U;
  }
  else if (centered_count < DBUS_CONFIRM_FRAMES)
  {
    ++centered_count;
  }
  if (stable_switch != 0U)
  {
    remoter = sample;
  }
}

uint8_t DBus_Is_Connected(void)
{
  return (stable_switch != 0U) && (dbus_fault == 0U) &&
         ((HAL_GetTick() - dbus_last_confirmed_tick) <= DBUS_ONLINE_MS);
}

/* Do not repeat stale stick samples during the longer switch dropout grace period. */
uint8_t DBus_Sticks_Fresh(void)
{
  return DBus_Is_Connected() && (HAL_GetTick() - dbus_last_valid_tick <= DBUS_CONFIRM_GAP_MS);
}

uint8_t DBus_Stable_Switch(void)
{
  return DBus_Is_Connected() ? stable_switch : 0U;
}

uint8_t DBus_Sticks_Centered(void)
{
  return DBus_Is_Connected() && (centered_count >= DBUS_CONFIRM_FRAMES) &&
         (HAL_GetTick() - dbus_last_valid_tick <= DBUS_CONFIRM_GAP_MS);
}

uint8_t DBus_New_Confirmation(void)
{
  return confirmed_this_step && DBus_Is_Connected();
}

/**
 * @brief 将 18 字节 DBUS 帧解包为通道、开关、鼠标和键盘状态。
 * @note 对摇杆中心死区和越界数据进行保护处理。
 */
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

  /* 2 位拨码仅 1、2、3 有效。滚轮按完整 16 位原值检查，避免截断伪造合法值。 */
  /* 实测接收机未使用滚轮时该字段为 0。仅此编码按中位处理，其余仍校验。 */
  uint16_t raw_wheel = (uint16_t)(buff[16] | (buff[17] << 8));
  int32_t wheel = raw_wheel == 0U ? 0 : (int32_t)raw_wheel - 1024;
  if ((abs(rc->ch1) > Remoter_CHMAX) || (abs(rc->ch2) > Remoter_CHMAX) ||
      (abs(rc->ch3) > Remoter_CHMAX) || (abs(rc->ch4) > Remoter_CHMAX) ||
      (wheel < -Remoter_CHMAX) || (wheel > Remoter_CHMAX) ||
      (rc->sw1 == 0U) || (rc->sw2 == 0U) || (buff[12] > 1U) || (buff[13] > 1U))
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
  rc->wheel = (int16_t)wheel;
}
