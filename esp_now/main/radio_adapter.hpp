#pragma once
#include "../common/spinel_application.hpp"
#include "status_led.hpp"
#include "bridge_events.hpp"
#include "driver/gpio.h"
#include "esp_event.h"
#include "radio_keys.hpp"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <array>
#include <atomic>
#include <cstdlib>
#include <cstring>

static_assert(CONFIG_ESP_WIFI_ESPNOW_MAX_ENCRYPT_NUM >= bridge::native_peer_capacity,
              "Use sdkconfig.esp_now with 17 encrypted peers");

class RadioAdapter {
public:
    void initialize()
    {
        input_ = xQueueCreate(rx_queue_capacity, sizeof(uint8_t));
        completion_ = xQueueCreate(1, sizeof(Completion));
        ESP_ERROR_CHECK(input_ && completion_ ? ESP_OK : ESP_ERR_NO_MEM);
        antenna();
        auto result = nvs_flash_init();
        if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            ESP_ERROR_CHECK(nvs_flash_erase());
            result = nvs_flash_init();
        }
        ESP_ERROR_CHECK(result);
        ESP_ERROR_CHECK(esp_event_loop_create_default());
        wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&config));
        ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_start());
        uint8_t protocols;
        ESP_ERROR_CHECK(esp_wifi_get_protocol(WIFI_IF_STA, &protocols));
        ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA, protocols | WIFI_PROTOCOL_LR));
        ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
        ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));
        ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, local_mac_));
        ESP_ERROR_CHECK(esp_now_init());
        std::memcpy(secret_, radio_keys::fleet_key, sizeof(secret_));
        ESP_ERROR_CHECK(radio_keys::install_pmk(secret_));
        ESP_ERROR_CHECK(esp_now_register_recv_cb(received));
        ESP_ERROR_CHECK(esp_now_register_send_cb(sent));
        ESP_ERROR_CHECK(peer(bridge::broadcast, true) ? ESP_OK : ESP_FAIL);
    }
    bool sign_probe(bridge::ByteView data, uint8_t *tag) const
    {
        return radio_keys::derive(secret_, data.data(), data.size(), tag);
    }
    bool replace_key(bridge::ByteView key)
    {
        if (key.size() != sizeof(secret_) || radio_keys::install_pmk(key.data()) != ESP_OK) return false;
        std::memcpy(secret_, key.data(), sizeof(secret_));
        return true;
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
        config.encrypt = mac != bridge::broadcast;
        if (config.encrypt && !radio_keys::pair(secret_, local_mac_, config.peer_addr, config.lmk)) return false;
        const auto result = esp_now_add_peer(&config);
        mbedtls_platform_zeroize(config.lmk, sizeof(config.lmk));
        if (result != ESP_OK) return false;
        if (apply_rate(mac, rate_)) return true;
        ESP_ERROR_CHECK(esp_now_del_peer(mac.data()));
        return false;
    }
    bool rate(uint32_t value, const std::set<bridge::Bytes> &peers)
    {
        if (active_ || !bridge::valid_phy_rate(value)) return false;
        if (!bridge::change_phy_rate(peers, rate_, value, apply_rate)) return false;
        rate_ = value;
        return true;
    }
    bool send(const bridge::Bytes &mac, const bridge::Bytes &wire)
    {
        if (wire.size() > bridge::radio_frame_limit) return false;
        active_ = true;
        sent_at_ = esp_timer_get_time();
        if (esp_now_send(mac.data(), wire.data(), wire.size()) == ESP_OK) return true;
        active_ = false;
        return false;
    }
    void poll(bridge::NetworkCore &core)
    {
        Completion completion;
        if (xQueueReceive(completion_, &completion, 0) == pdTRUE) {
            active_ = false;
            core.radio_complete(completion.success, completion.at_ms);
        }
        // A late callback after a timeout must never complete a newer operation.
        if (lost_completion_.exchange(false)) abort();
        if (active_ && esp_timer_get_time() - sent_at_ >= 1000000) abort();
        uint8_t slot;
        for (unsigned i = 0; i < bridge::radio_receive_batch && xQueueReceive(input_, &slot, 0) == pdTRUE; ++i) {
            const auto &packet = rx_packets_[slot];
            if (packet.delivery == bridge::Delivery::unicast && !esp_now_is_peer_exist(packet.mac)) ++drops_;
            else core.receive(bridge::Bytes(packet.mac, packet.mac + 6),
                              bridge::ByteView(packet.data, packet.size), packet.delivery, packet.rssi);
            release_rx_slot(slot);
        }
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
    static bool apply_rate(const bridge::Bytes &mac, uint32_t value)
    {
        constexpr wifi_phy_rate_t native_rates[]{
            WIFI_PHY_RATE_LORA_250K, WIFI_PHY_RATE_LORA_500K, WIFI_PHY_RATE_1M_L,
            WIFI_PHY_RATE_2M_L, WIFI_PHY_RATE_5M_L, WIFI_PHY_RATE_6M, WIFI_PHY_RATE_9M,
            WIFI_PHY_RATE_11M_L, WIFI_PHY_RATE_12M, WIFI_PHY_RATE_18M, WIFI_PHY_RATE_24M};
        static_assert(sizeof(native_rates) / sizeof(native_rates[0]) == bridge::phy_rates_kbps.size());
        auto found = std::find(bridge::phy_rates_kbps.begin(), bridge::phy_rates_kbps.end(), value);
        if (found == bridge::phy_rates_kbps.end()) return false;
        esp_now_rate_config_t config{};
        config.rate = native_rates[found - bridge::phy_rates_kbps.begin()];
        config.phymode = value <= 500 ? WIFI_PHY_MODE_LR : WIFI_PHY_MODE_11G;
        if (value == 1000 || value == 2000 || value == 5500 || value == 11000)
            config.phymode = WIFI_PHY_MODE_11B;
        return esp_now_set_peer_rate_config(mac.data(), &config) == ESP_OK;
    }
    static constexpr unsigned rx_queue_capacity = 16;
    static constexpr unsigned rx_slot_count = rx_queue_capacity + 1;
    static_assert(rx_slot_count < 32);
    struct Packet { uint8_t mac[6]; uint16_t size; int8_t rssi; bridge::Delivery delivery; uint8_t data[bridge::radio_frame_limit]; };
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
        if (size < 0 || size > int(bridge::radio_frame_limit) || !enqueue_received(info, data, size))
            ++drops_;
        bridge_wake();
    }
    static bool enqueue_received(const esp_now_recv_info_t *info, const uint8_t *data, uint16_t size)
    {
        const bool group = info->des_addr[0] & 1;
        if (group && std::memcmp(info->des_addr, bridge::broadcast.data(), 6)) return false;
        const auto free_slots = free_rx_slots_.load(std::memory_order_relaxed);
        if (!free_slots) return false;
        const auto slot = uint8_t(__builtin_ctz(free_slots));
        // Only the Wi-Fi task claims slots. The application task returns them.
        free_rx_slots_.fetch_and(~(uint32_t{1} << slot), std::memory_order_acquire);
        auto &packet = rx_packets_[slot];
        std::memcpy(packet.mac, info->src_addr, 6);
        std::memcpy(packet.data, data, size);
        packet.delivery = group ? bridge::Delivery::broadcast : bridge::Delivery::unicast;
        packet.size = size;
        packet.rssi = info->rx_ctrl->rssi;
        if (xQueueSend(input_, &slot, 0) == pdTRUE) return true;
        release_rx_slot(slot);
        return false;
    }
    static void release_rx_slot(uint8_t slot)
    {
        free_rx_slots_.fetch_or(uint32_t{1} << slot, std::memory_order_release);
    }
    struct Completion { uint64_t at_ms; bool success; };
    static void sent(const uint8_t *, esp_now_send_status_t status)
    {
        status_led_toggle();
        const Completion completion{uint64_t(esp_timer_get_time() / 1000), status == ESP_NOW_SEND_SUCCESS};
        if (xQueueSend(completion_, &completion, 0) != pdTRUE) lost_completion_.store(true);
        bridge_wake();
    }
    inline static QueueHandle_t input_ = nullptr, completion_ = nullptr;
    inline static std::array<Packet, rx_slot_count> rx_packets_{};
    inline static std::atomic<uint32_t> free_rx_slots_{(uint32_t{1} << rx_slot_count) - 1};
    inline static std::atomic<uint32_t> drops_{0};
    inline static std::atomic<bool> lost_completion_{false};
    uint8_t secret_[bridge::fleet_key_size]{};
    uint8_t local_mac_[6]{};
    bool active_ = false;
    uint8_t channel_ = 1;
    uint32_t rate_ = 1000;
    int64_t sent_at_ = 0;
};
