#pragma once
#include "../common/network_core.hpp"
#include "status_led.hpp"
#include "bridge_events.hpp"
#include "driver/gpio.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <atomic>
#include <cstdlib>
#include <cstring>

class RadioAdapter {
public:
    void initialize()
    {
        input_ = xQueueCreate(16, sizeof(Packet));
        completion_ = xQueueCreate(1, sizeof(bool));
        ESP_ERROR_CHECK(input_ && completion_ ? ESP_OK : ESP_ERR_NO_MEM);
        antenna();
        auto result = nvs_flash_init();
        if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            ESP_ERROR_CHECK(nvs_flash_erase());
            result = nvs_flash_init();
        }
        ESP_ERROR_CHECK(result);
        ESP_ERROR_CHECK(esp_netif_init());
        ESP_ERROR_CHECK(esp_event_loop_create_default());
        wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&config));
        ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_start());
        ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
        ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));
        ESP_ERROR_CHECK(esp_now_init());
        ESP_ERROR_CHECK(esp_now_register_recv_cb(received));
        ESP_ERROR_CHECK(esp_now_register_send_cb(sent));
        ESP_ERROR_CHECK(peer(bridge::broadcast, true) ? ESP_OK : ESP_FAIL);
    }
    bool channel(uint8_t value)
    {
        if (value == channel_) return true;
        if (active_) return false;
        if (esp_wifi_set_channel(value, WIFI_SECOND_CHAN_NONE) != ESP_OK) return false;
        channel_ = value;
        return true;
    }
    bool peer(const bridge::Bytes &mac, bool insert)
    {
        bool exists = esp_now_is_peer_exist(mac.data());
        if (!insert) return !exists || esp_now_del_peer(mac.data()) == ESP_OK;
        if (exists) return true;
        esp_now_peer_info_t config{};
        std::memcpy(config.peer_addr, mac.data(), 6);
        config.ifidx = WIFI_IF_STA;
        return esp_now_add_peer(&config) == ESP_OK;
    }
    bool send(const bridge::Bytes &mac, const bridge::Bytes &wire)
    {
        if (wire.size() > 1470) return false;
        active_ = true;
        sent_at_ = esp_timer_get_time();
        if (esp_now_send(mac.data(), wire.data(), wire.size()) == ESP_OK) return true;
        active_ = false;
        return false;
    }
    void poll(bridge::NetworkCore &core)
    {
        bool success;
        if (xQueueReceive(completion_, &success, 0) == pdTRUE) {
            active_ = false;
            core.radio_complete(success);
        }
        // A late callback after a timeout must never complete a newer operation.
        if (lost_completion_.exchange(false)) abort();
        if (active_ && esp_timer_get_time() - sent_at_ >= 1000000) abort();
        Packet packet;
        for (int i = 0; i < 8 && xQueueReceive(input_, &packet, 0) == pdTRUE; ++i)
            core.receive(bridge::Bytes(packet.mac, packet.mac + 6),
                         bridge::Bytes(packet.data, packet.data + packet.size), packet.rssi);
        core.receive_drops(drops_.exchange(0));
    }
    bool has_events() const
    {
        return uxQueueMessagesWaiting(input_) || uxQueueMessagesWaiting(completion_);
    }
    uint64_t next_deadline() const
    {
        return active_ ? uint64_t((sent_at_ + 999) / 1000) + 1000 : UINT64_MAX;
    }
private:
    struct Packet { uint8_t mac[6]; uint16_t size; int8_t rssi; uint8_t data[1470]; };
    static void antenna()
    {
#if CONFIG_BRIDGE_XIAO_C6
        ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_3, 0));
        ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_14, 0));
        ESP_ERROR_CHECK(gpio_set_direction(GPIO_NUM_3, GPIO_MODE_OUTPUT));
        ESP_ERROR_CHECK(gpio_set_direction(GPIO_NUM_14, GPIO_MODE_OUTPUT));
#endif
    }
    static void received(const esp_now_recv_info_t *info, const uint8_t *data, int size)
    {
        status_led_toggle();
        if (size < 0 || size > 1470) { ++drops_; bridge_wake(); return; }
        Packet packet;
        std::memcpy(packet.mac, info->src_addr, 6);
        std::memcpy(packet.data, data, size);
        packet.size = size;
        packet.rssi = info->rx_ctrl->rssi;
        if (xQueueSend(input_, &packet, 0) != pdTRUE) ++drops_;
        bridge_wake();
    }
    static void sent(const uint8_t *, esp_now_send_status_t status)
    {
        status_led_toggle();
        bool success = status == ESP_NOW_SEND_SUCCESS;
        if (xQueueSend(completion_, &success, 0) != pdTRUE) lost_completion_.store(true);
        bridge_wake();
    }
    inline static QueueHandle_t input_ = nullptr, completion_ = nullptr;
    inline static std::atomic<uint32_t> drops_{0};
    inline static std::atomic<bool> lost_completion_{false};
    bool active_ = false;
    uint8_t channel_ = 1;
    int64_t sent_at_ = 0;
};
