#include "../../firmware/common/serial_frame.hpp"
#include <stdexcept>
int main()
{
    for (std::size_t size : {std::size_t(0), std::size_t(256), bridge::payload_limit}) {
        std::vector<uint8_t> data(size);
        for (std::size_t i = 0; i < size; ++i) data[i] = i % 256;
        auto wire = bridge::encode(data.data(), size);
        bridge::Decoder parser;
        int count = 0;
        for (auto byte : wire) parser.accept(byte, [&](const auto &result) {
            if (result != data) throw std::runtime_error("round trip mismatch");
            ++count;
        });
        if (count != 1) throw std::runtime_error("delivery count");
    }
    bridge::Decoder parser;
    auto oversized = bridge::encode(std::vector<uint8_t>(1491, 65).data(), 1491);
    for (auto byte : oversized) parser.accept(byte, [](const auto &) {
        throw std::runtime_error("oversized frame accepted");
    });
}
