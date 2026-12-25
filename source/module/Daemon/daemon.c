/** @file daemon.c
 *  @brief 参考 Basic_Third_Hero 的设备注册和离线回调，用接收时间代替周期倒计数。
 */
#include "daemon.h"
#include <stddef.h>

#define DAEMON_CAPACITY 8U

struct DaemonInstance {
    Daemon_Init_Config_s config;
    uint32_t last_rx_ms;
    bool armed;
};

static DaemonInstance instances[DAEMON_CAPACITY];
static size_t instance_count;

DaemonInstance *DaemonRegister(const Daemon_Init_Config_s *config)
{
    if (config == NULL || config->timeout_ms == 0U || instance_count >= DAEMON_CAPACITY) {
        return NULL;
    }
    DaemonInstance *instance = &instances[instance_count++];
    instance->config = *config;
    return instance;
}

void DaemonReload(DaemonInstance *instance, uint32_t rx_ms)
{
    if (instance != NULL) {
        instance->last_rx_ms = rx_ms;
        instance->armed = true;
    }
}

bool DaemonIsOnline(const DaemonInstance *instance, uint32_t now_ms)
{
    return instance != NULL && instance->armed &&
           (uint32_t)(now_ms - instance->last_rx_ms) < instance->config.timeout_ms;
}

void DaemonTask(uint32_t now_ms)
{
    for (size_t i = 0; i < instance_count; ++i) {
        DaemonInstance *instance = &instances[i];
        if (instance->armed && !DaemonIsOnline(instance, now_ms)) {
            instance->armed = false;
            if (instance->config.callback != NULL) {
                instance->config.callback(instance->config.owner_id);
            }
        }
    }
}
