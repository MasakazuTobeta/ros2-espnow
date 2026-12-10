#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace bridge {
constexpr std::size_t payload_limit = 1490;

inline std::vector<uint8_t> encode(const uint8_t *data, std::size_t size)
{
    std::vector<uint8_t> frame{2};
    for (std::size_t i = 0; i < size; ++i) {
        if (data[i] == 2 || data[i] == 3 || data[i] == 27) {
            frame.push_back(27);
        }
        frame.push_back(data[i]);
    }
    frame.push_back(3);
    return frame;
}

class Decoder {
public:
    template<class Deliver>
    void accept(uint8_t byte, Deliver deliver)
    {
        if (escaped_) {
            escaped_ = false;
            append(byte);
        } else if (byte == 2) {
            active_ = true;
            bytes_.clear();
        } else if (active_) {
            consume(byte, deliver);
        }
    }

private:
    void append(uint8_t byte)
    {
        if (bytes_.size() == payload_limit) {
            active_ = false;
            bytes_.clear();
            return;
        }
        bytes_.push_back(byte);
    }

    template<class Deliver>
    void consume(uint8_t byte, Deliver deliver)
    {
        if (byte == 27) {
            escaped_ = true;
        } else if (byte == 3) {
            deliver(bytes_);
            active_ = false;
            bytes_.clear();
        } else {
            append(byte);
        }
    }

    bool active_ = false;
    bool escaped_ = false;
    std::vector<uint8_t> bytes_;
};
}
