/* Host integration test: mock peripherals and time, run the project's actual control code. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define UNUSED(x) (void)(x)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define HAL_UART_STATE_READY 0
#define HAL_UART_ERROR_NONE 0
#define HAL_OK 0
enum { USART1_BASE = 1, USART2_BASE, USART3_BASE, UART5_BASE, UART7_BASE, USART10_BASE };
enum { USART1 = USART1_BASE, USART2 = USART2_BASE, USART3 = USART3_BASE, UART5 = UART5_BASE, UART7 = UART7_BASE };
typedef struct { int Instance, ErrorCode, RxState; } UART_HandleTypeDef;
static UART_HandleTypeDef huart5 = { .Instance = UART5 };
static uint32_t now;
static uint8_t *rx;
static int fail_once;
static uint32_t HAL_GetTick(void) { return now; }
static void osDelay(int ticks) { now += ticks; }
static int HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *h, uint8_t *buf, uint16_t len)
{
    assert(len == 36 && h == &huart5);
    if (fail_once) {
        fail_once = 0;
        return 1;
    }
    h->RxState = 1;
    h->ErrorCode = 0;
    rx = buf;
    return HAL_OK;
}
static void HAL_UART_AbortReceive(UART_HandleTypeDef *h) { h->RxState = 0; }
static void HAL_UART_Transmit_IT(UART_HandleTypeDef *h, uint8_t *buf, uint16_t len) {}

#define CAN1_PORT 1
typedef struct { float yaw_deg, yaw_rate_dps; uint32_t update_ms; } IMU_Heading_t;
static uint8_t IMU_GetHeading(IMU_Heading_t *h) { h->update_ms = now; return 1; }
typedef struct { int port, id; } CanConfig;
typedef struct {
    CanConfig can_cfg;
    struct { CanConfig can_msg; int16_t motor_speed; } motor_msg[4];
} DJI_motor_t;
static int frames;
static int16_t output[4];
static void Motor_DJI_Init(DJI_motor_t *m)
{
    assert(m->can_cfg.port == 1 && m->can_cfg.id == 0x200);
    for (int i = 0; i < 4; ++i) {
        assert(m->motor_msg[i].can_msg.id == 0x201 + i);
    }
}
static void Motor_DJI_Refresh(DJI_motor_t *m) {}
static void set_motor_parameter(DJI_motor_t *m, int16_t a, int16_t b, int16_t c, int16_t d)
{
    ++frames;
    output[0] = a; output[1] = b; output[2] = c; output[3] = d;
}

#include "uart_api.c"
#include "uart_bsp.c"
#include "daemon.c"
#include "DBusSys.c"
#include "tool.c"
#include "PIDtool.c"
#include "omni_mecanum_kinematics.c"
#include "chassis_heading.c"
#include "chassis_motion.c"
#include "chassis_motor.c"
#include "chassis_safety.c"
#include "chassis_command.c"
#include "chassis.c"

static void receive_sticks(int ch2, int ch3, int sw2, int size)
{
    assert(huart5.RxState == 1);
    uint64_t bits = 1024ULL | ((uint64_t)(ch2 + 1024) << 11) | ((uint64_t)(ch3 + 1024) << 22) |
                    (1024ULL << 33) | ((uint64_t)sw2 << 44) | (1ULL << 46);
    memset(rx, 0, 36);
    for (int i = 0; i < 6; ++i) {
        rx[i] = bits >> (8 * i);
    }
    huart5.RxState = 0;
    HAL_UARTEx_RxEventCallback(&huart5, size);
}

static void receive(int ch2, int sw2, int size)
{
    receive_sticks(ch2, 0, sw2, size);
}

static void cycle(int moving)
{
    int previous = frames;
    ChassisTask();
    assert(frames == previous + 1);
    for (int i = 0; i < 4; ++i) {
        assert(moving ? output[i] != 0 : output[i] == 0);
        if (!moving) {
            assert(wheel[i].speed_pid.error[0] == 0 && !heading_locked);
        }
    }
}

static void count_loss(void *owner)
{
    ++*(int *)owner;
}

int main(void)
{
    int losses = 0;
    Daemon_Init_Config_s config = { .timeout_ms = 10, .callback = count_loss, .owner_id = &losses };
    DaemonInstance *device = DaemonRegister(&config);
    assert(device && !DaemonIsOnline(device, 0));
    DaemonReload(device, 0);
    DaemonTask(9);
    assert(losses == 0);
    DaemonTask(10);
    DaemonTask(11);
    assert(losses == 1);
    DaemonReload(device, 12);
    DaemonTask(22);
    assert(losses == 2);

    ChassisInit();
    cycle(0);
    DBus_Init();
    cycle(0);
    for (int direction = -1; direction <= 1; direction += 2) {
        receive_sticks(0, direction * 660, 1, 18);
        DBus_Refresh();
        cycle(1);
        assert(!heading_locked);
        for (int i = 0; i < 4; ++i) {
            assert(output[i] * direction > 0); // Negative yaw command gives positive wheel speeds.
        }
    }
    receive_sticks(0, 660, 2, 18);
    DBus_Refresh();
    cycle(0);
    receive(660, 1, 18);
    DBus_Refresh();
    cycle(1);
    assert(heading_locked && output[0] == 15000);
    Chassis_Ctrl_Cmd_s forward = { .vx = 1.0f };
    assert(ChassisHeadingUpdate(forward, 2.0f, 0.0f, 1) > 0.0f); // Original heading sign.
    now = 90;
    receive(0, 1, 17);
    DBus_Refresh();
    receive(0, 1, 19);
    DBus_Refresh();
    receive(661, 1, 18);
    DBus_Refresh();
    receive(0, 0, 18);
    DBus_Refresh();
    huart5.ErrorCode = 1;
    receive(0, 1, 18);
    DBus_Refresh();
    now = 99;
    cycle(1);
    now = 100;
    cycle(0); // Even if Remoter has not run since t=90.
    DBus_Refresh();
    assert(remoter.ch2 == 0);
    cycle(0);

    receive(-660, 3, 18);
    DBus_Refresh();
    cycle(1); // First good frame, stick held, no unlock.
    assert(output[0] == -15000);
    receive(660, 2, 18);
    DBus_Refresh();
    cycle(0);

    fail_once = 1;
    HAL_UART_ErrorCallback(&huart5);
    DBus_Refresh();
    receive(660, 1, 18);
    now += 101;
    DBus_Refresh();
    cycle(0); // A delayed decode cannot make a stale frame fresh.

    now = UINT32_MAX - 49U;
    receive(660, 1, 18);
    DBus_Refresh();
    now = 49;
    cycle(1);
    now = 50;
    cycle(0);
    DBus_Refresh();
    receive(660, 2, 18);
    DBus_Refresh();
    cycle(0);
    for (int i = 0; i < 1000; ++i) {
        now += 10;
        receive(660, 1, 18);
        DBus_Refresh();
        cycle(1); // Repeated identical frames still refresh the watchdog.
    }
    puts("DBUS loss/recovery and chassis output checks passed");
}
