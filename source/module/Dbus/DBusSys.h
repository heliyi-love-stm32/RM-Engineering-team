#ifndef DBUSSYS_H
#define DBUSSYS_H


#include "main.h"
#include "uart_api.h"
#include "keyBoard.h"

#define DBUS_BUFF_SIZE	18
#define Remoter_CHMAX 660
#define DBUS_STICK_DEADZONE 30

typedef struct 
{
  /* rocker channel information */
  int16_t ch1;
  int16_t ch2;
  int16_t ch3;
  int16_t ch4;
  /* left and right lever information */
  uint8_t sw1;
  uint8_t sw2;
  /* mouse movement and button information */
  keyboard_t keyboard;
  int16_t wheel;
}rc_info_t;

void get_dr16_data(rc_info_t *rc, uint8_t buff[]);
uint8_t DBus_Init(void);
void DBus_Refresh(void);
uint8_t DBus_Is_Connected(void);
uint8_t DBus_Sticks_Fresh(void);
/* 左拨杆连续三帧确认后的档位。启动未确认、异常或失联时返回 0。 */
uint8_t DBus_Stable_Switch(void);
/* 在线且右摇杆两轴连续三个有效帧均在死区内。 */
uint8_t DBus_Sticks_Centered(void);
/* 本次 Refresh 消费了新到达且通过多帧确认的遥控帧。 */
uint8_t DBus_New_Confirmation(void);

extern rc_info_t remoter;


#endif // !DBUSSYS_H
