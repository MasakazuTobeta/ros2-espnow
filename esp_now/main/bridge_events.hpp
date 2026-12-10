#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <atomic>

inline TaskHandle_t bridge_task = nullptr;
inline std::atomic<bool> serial_tx_waiting{false};

inline void bridge_wake()
{
    xTaskNotifyGive(bridge_task);
}

inline void bridge_wake_from_isr(BaseType_t *woken)
{
    vTaskNotifyGiveFromISR(bridge_task, woken);
}
