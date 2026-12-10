#include "../common/network_core.hpp"
#include "status_led.hpp"
#include "soc/soc_caps.h"
#if CONFIG_BRIDGE_ESP_NOW
#include "radio_adapter.hpp"
#endif
#include "driver/uart.h"
#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include "driver/usb_serial_jtag.h"
#endif
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
void serial_init()
{
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    auto config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    config.rx_buffer_size = 4096;
    config.tx_buffer_size = 4096;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&config));
#else
    uart_config_t config{};
    config.baud_rate = 115200;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &config));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_0, 1, 3, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 4096, 0, 0, nullptr, 0));
#endif
}

int serial_read(uint8_t *data, size_t size)
{
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    return usb_serial_jtag_read_bytes(data, size, 0);
#else
    return uart_read_bytes(UART_NUM_0, data, size, 0);
#endif
}

int serial_write(const uint8_t *data, size_t size)
{
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    return usb_serial_jtag_write_bytes(data, size, 0);
#else
    return uart_tx_chars(UART_NUM_0, reinterpret_cast<const char *>(data), size);
#endif
}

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
            uint8_t bytes[256];
            auto count = serial_read(bytes, sizeof(bytes));
            for (int i = 0; i < count; ++i)
                decoder_.accept(bytes[i], [this](const auto &data) { core_.usb(data); });
#if CONFIG_BRIDGE_ESP_NOW
            radio.poll(core_);
#endif
            const auto now_ms = esp_timer_get_time() / 1000;
            core_.tick(now_ms);
            write_output();
            status_led_update(now_ms);
            vTaskDelay(1);
        }
    }
private:
    bool output(const bridge::Bytes &data)
    {
        if (output_.size() >= 32) return false;
        output_.push_back(bridge::hdlc(data));
        return true;
    }
    void write_output()
    {
        if (output_.empty()) return;
        auto &frame = output_.front();
        auto count = serial_write(frame.data() + offset_, frame.size() - offset_);
        if (count > 0) offset_ += count;
        if (offset_ == frame.size()) { output_.pop_front(); offset_ = 0; }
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
