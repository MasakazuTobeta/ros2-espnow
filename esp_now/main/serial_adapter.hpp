#pragma once
#include "bridge_events.hpp"
#include "soc/soc_caps.h"
#include "driver/uart.h"
#include "driver/uart_select.h"
#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_select.h"
#endif
#include <algorithm>

#if SOC_USB_SERIAL_JTAG_SUPPORTED
inline void serial_notify(usj_select_notif_t event, BaseType_t *woken)
{
    if (event != USJ_SELECT_WRITE_NOTIF || serial_tx_waiting.load())
        bridge_wake_from_isr(woken);
}
#else
inline void serial_notify(uart_port_t, uart_select_notif_t event, BaseType_t *woken)
{
    if (event != UART_SELECT_WRITE_NOTIF || serial_tx_waiting.load())
        bridge_wake_from_isr(woken);
}
#endif

inline void serial_init()
{
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    auto config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    config.rx_buffer_size = 4096;
    config.tx_buffer_size = 4096;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&config));
    usb_serial_jtag_set_select_notif_callback(serial_notify);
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
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 4096, 4096, 0, nullptr, 0));
    uart_set_select_notif_callback(UART_NUM_0, serial_notify);
#endif
}

inline int serial_read(uint8_t *data, size_t size)
{
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    return usb_serial_jtag_read_bytes(data, size, 0);
#else
    return uart_read_bytes(UART_NUM_0, data, size, 0);
#endif
}

inline bool serial_read_ready()
{
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    return usb_serial_jtag_read_ready();
#else
    size_t available = 0;
    ESP_ERROR_CHECK(uart_get_buffered_data_len(UART_NUM_0, &available));
    return available != 0;
#endif
}

inline int serial_write(const uint8_t *data, size_t size)
{
    // Arm before the write to retain notifications that race with a full buffer.
    serial_tx_waiting.store(true);
    size = std::min(size, size_t(64));
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    auto count = usb_serial_jtag_write_bytes(data, size, 0);
#else
    size_t available = 0;
    ESP_ERROR_CHECK(uart_get_tx_buffer_free_size(UART_NUM_0, &available));
    // This task is the only UART writer; ISR activity can only free space.
    auto count = available ? uart_write_bytes(UART_NUM_0, data, std::min(size, available)) : 0;
#endif
    if (count > 0) serial_tx_waiting.store(false);
    return count;
}
