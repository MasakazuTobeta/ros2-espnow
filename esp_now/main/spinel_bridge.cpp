#include "../common/network_core.hpp"
#include "status_led.hpp"
#include "soc/soc_caps.h"
#if CONFIG_BRIDGE_ESP_NOW
#include "radio_adapter.hpp"
#endif
#include "serial_adapter.hpp"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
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
class Application {
public:
    explicit Application(const bridge::Bytes &mac)
        : core_(mac, send_radio, [this](const auto &data) { return output(data); },
                radio_enabled, radio_enabled ? 19 : 20)
    {
#if CONFIG_BRIDGE_ESP_NOW
        core_.set_channel = [](uint8_t value) { return radio.channel(value); };
        core_.change_peer = [](const auto &peer, bool insert) { return radio.peer(peer, insert); };
#endif
    }

    void run()
    {
        for (;;) {
            core_.update_time(esp_timer_get_time() / 1000);
            read_input();
#if CONFIG_BRIDGE_ESP_NOW
            radio.poll(core_);
#endif
            const auto now_ms = esp_timer_get_time() / 1000;
            core_.tick(now_ms);
            bool progress = write_output();
            status_led_update(now_ms);
            wait(progress);
        }
    }
private:
    void read_input()
    {
        uint8_t bytes[1024];
        for (unsigned batch = 0; batch < 4; ++batch) {
            auto count = serial_read(bytes, sizeof(bytes));
            if (count <= 0) break;
            for (int i = 0; i < count; ++i)
                decoder_.accept(bytes[i], [this](const auto &data) { core_.usb(data); });
        }
    }
    void wait(bool output_progress)
    {
        if (serial_read_ready() || (output_progress && !output_.empty())) return;
        auto deadline = std::min(core_.next_deadline(), status_led_deadline());
#if CONFIG_BRIDGE_ESP_NOW
        if (radio.has_events()) return;
        deadline = std::min(deadline, radio.next_deadline());
#endif
        const auto now = uint64_t(esp_timer_get_time() / 1000);
        TickType_t ticks = portMAX_DELAY;
        if (deadline != UINT64_MAX) {
            if (deadline <= now) return;
            ticks = std::max(TickType_t(1), pdMS_TO_TICKS(deadline - now));
        }
        ulTaskNotifyTake(pdTRUE, ticks);
    }
    bool output(const bridge::Bytes &data)
    {
        if (output_.size() >= 32) return false;
        output_.push_back(bridge::hdlc(data));
        return true;
    }
    bool write_output()
    {
        if (output_.empty()) return false;
        auto &frame = output_.front();
        auto count = serial_write(frame.data() + offset_, frame.size() - offset_);
        if (count > 0) offset_ += count;
        if (offset_ == frame.size()) { output_.pop_front(); offset_ = 0; }
        return count > 0;
    }
    bridge::HdlcDecoder decoder_;
    std::deque<bridge::Bytes> output_;
    size_t offset_ = 0;
    bridge::NetworkCore core_;
};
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
    Application application(mac);
    application.run();
}
