#include "../../esp_now/common/serial_output.hpp"
#include <algorithm>
#include <stdexcept>

void require(bool value)
{
    if (!value) throw std::runtime_error("Serial output check failed");
}

void saturated_notifications_preserve_reply()
{
    bridge::SerialOutput output;
    std::vector<bridge::Bytes> expected;
    for (unsigned i = 0; i < 31; ++i) {
        bridge::Bytes frame{0x80, 6, 1, uint8_t(i), 0x7d, 0x7e};
        require(output.push(frame));
        expected.push_back(frame);
    }
    const bool notification_rejected = !output.push({0x80, 6, 1, 99});
    const bridge::Bytes reply{0x81, 6, 0, 0};
    // Also test reply admission against the old queue after its last free slot was consumed.
    require(output.push(reply));
    require(notification_rejected);
    require(!output.push({0x82, 6, 0, 0}));
    expected.insert(expected.begin(), reply);
    bridge::HdlcDecoder decoder;
    std::vector<bridge::Bytes> received;
    bool blocked = true;
    auto writer = [&](const uint8_t *data, size_t size) {
        blocked = !blocked;
        if (!blocked) return 0;
        size = std::min(size, size_t(3));
        for (size_t i = 0; i < size; ++i)
            decoder.accept(data[i], [&](const auto &value) { received.push_back(value); });
        return int(size);
    };
    for (unsigned i = 0; i < 1000 && !output.empty(); ++i) output.write(writer);
    require(output.empty() && received == expected);
    require(!output.push({}));
    require(!output.write(writer));
    require(output.push({0x80, 6, 1, 42}));
    while (!output.empty()) output.write(writer);
    require(received.back() == bridge::Bytes({0x80, 6, 1, 42}));
}

void reply_waits_for_partial_frame_only()
{
    bridge::SerialOutput output;
    bridge::Bytes first{0x80,6,1,0x7d}, second{0x80,6,1,0x7e}, reply{0x81,6,0,0};
    std::vector<bridge::Bytes> received;
    bridge::HdlcDecoder decoder;
    auto writer = [&](const uint8_t *data, size_t size) {
        size = std::min(size, size_t(2));
        for (size_t i = 0; i < size; ++i)
            decoder.accept(data[i], [&](const auto &value) { received.push_back(value); });
        return int(size);
    };
    require(output.push(first) && output.push(second));
    require(output.write(writer));
    require(output.push(reply));
    while (!output.empty()) output.write(writer);
    require(received == std::vector<bridge::Bytes>({first, reply, second}));
}

int main()
{
    saturated_notifications_preserve_reply();
    reply_waits_for_partial_frame_only();
}
