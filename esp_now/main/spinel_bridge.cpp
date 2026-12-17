#include "../common/spinel_application.hpp"
#include "status_led.hpp"
#include "soc/soc_caps.h"
#if CONFIG_BRIDGE_ESP_NOW
#include "radio_adapter.hpp"
#include "esp_random.h"
#endif
#include "serial_adapter.hpp"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
#if CONFIG_BRIDGE_ESP_NOW
RadioAdapter radio;
constexpr bool radio_enabled = true;
#else
constexpr bool radio_enabled = false;
#endif

bool send_radio(const bridge::Bytes &mac, const bridge::Bytes &wire)
{
#if CONFIG_BRIDGE_ESP_NOW
    return radio.send(mac, wire);
#else
    (void)mac;
    (void)wire;
    return false;
#endif
}
uint64_t now_ms()
{
    return esp_timer_get_time() / 1000;
}

void poll_radio(bridge::NetworkCore &core)
{
#if CONFIG_BRIDGE_ESP_NOW
    radio.poll(core);
#else
    (void)core;
#endif
}

void wait(const bridge::SpinelApplication &application, bool output_progress)
{
    if (serial_read_ready() || (output_progress && application.has_output())) return;
    const auto now = now_ms();
    // Even LED-free, radio-disabled builds must service the task watchdog.
    auto deadline = std::min({application.next_deadline(), status_led_deadline(), now + 1000});
#if CONFIG_BRIDGE_ESP_NOW
    if (radio.has_events()) return;
    deadline = std::min(deadline, radio.next_deadline());
#endif
    if (deadline <= now) return;
    auto ticks = std::max(TickType_t(1), pdMS_TO_TICKS(deadline - now));
    ulTaskNotifyTake(pdTRUE, ticks);
}

void run(const bridge::Bytes &mac)
{
    bridge::SpinelApplication application(mac, send_radio, radio_enabled,
        radio_enabled ? bridge::native_peer_capacity : 20);
#if CONFIG_BRIDGE_ESP_NOW
    auto &core = application.network();
    core.set_channel = [](uint8_t value) { return radio.channel(value); };
    core.change_peer = [](const auto &peer, bool insert) { return radio.peer(peer, insert); };
    core.probes.random = esp_fill_random;
    core.probes.sign = [](auto data, auto *tag) { return radio.sign_probe(data, tag); };
    core.set_fleet_key = [](auto key) { return radio.replace_key(key); };
    core.set_rate = [](auto value, const auto &peers) { return radio.rate(value, peers); };
#endif
    for (;;) {
        const bool progress = application.step(now_ms, serial_read, poll_radio, serial_write);
        status_led_update(now_ms());
        ESP_ERROR_CHECK(esp_task_wdt_reset());
        wait(application, progress);
    }
}
}

extern "C" void app_main()
{
    esp_log_level_set("*", ESP_LOG_NONE);
    bridge_task = xTaskGetCurrentTaskHandle();
    status_led_init();
    serial_init();
#if CONFIG_BRIDGE_ESP_NOW
    radio.initialize();
#endif
    bridge::Bytes mac(6);
    ESP_ERROR_CHECK(esp_read_mac(mac.data(), ESP_MAC_WIFI_STA));
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    run(mac);
}
