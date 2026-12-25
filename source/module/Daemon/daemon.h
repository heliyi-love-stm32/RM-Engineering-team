#ifndef DAEMON_H
#define DAEMON_H

#include <stdint.h>
#include <stdbool.h>

typedef struct DaemonInstance DaemonInstance;
typedef struct {
    uint32_t timeout_ms;
    void (*callback)(void *owner_id);
    void *owner_id;
} Daemon_Init_Config_s;

/** @brief 静态注册，首次有效接收前离线。配置无效或池满返回 NULL。 */
DaemonInstance *DaemonRegister(const Daemon_Init_Config_s *config);
/** @brief 收到有效数据后用接收时刻喂狗，与 now_ms 使用同一毫秒时基。 */
void DaemonReload(DaemonInstance *instance, uint32_t rx_ms);
/** @brief 即时检查，无需等待离线回调执行。 */
bool DaemonIsOnline(const DaemonInstance *instance, uint32_t now_ms);
/** @brief 由同一个管理任务周期调用，在线转离线时回调一次。 */
void DaemonTask(uint32_t now_ms);

#endif
