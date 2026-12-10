#pragma once
#include "../common/status_led.hpp"
#if CONFIG_BRIDGE_XIAO_C6_LED
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
inline bridge::StatusLed status_led_state;
inline portMUX_TYPE status_led_lock = portMUX_INITIALIZER_UNLOCKED;
#endif

inline void status_led_init()
{
#if CONFIG_BRIDGE_XIAO_C6_LED
    ESP_ERROR_CHECK(gpio_reset_pin(GPIO_NUM_15));
    ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_15, 0));
    ESP_ERROR_CHECK(gpio_set_direction(GPIO_NUM_15, GPIO_MODE_OUTPUT));
#endif
}

inline void status_led_toggle()
{
#if CONFIG_BRIDGE_XIAO_C6_LED
    portENTER_CRITICAL(&status_led_lock);
    gpio_set_level(GPIO_NUM_15, !status_led_state.toggle());
    portEXIT_CRITICAL(&status_led_lock);
#endif
}

inline void status_led_update(uint64_t now_ms)
{
#if CONFIG_BRIDGE_XIAO_C6_LED
    if (status_led_state.heartbeat_due(now_ms)) status_led_toggle();
#else
    (void)now_ms;
#endif
}

inline uint64_t status_led_deadline()
{
#if CONFIG_BRIDGE_XIAO_C6_LED
    return status_led_state.next_deadline();
#else
    return UINT64_MAX;
#endif
}
