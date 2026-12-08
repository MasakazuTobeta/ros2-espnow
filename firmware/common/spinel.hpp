#pragma once

#include <cstdint>
#include <stdexcept>
#include <vector>

namespace bridge {
using Bytes = std::vector<uint8_t>;

inline void number(Bytes &out, uint64_t value, unsigned width, bool big = false)
{
    for (unsigned i = 0; i < width; ++i) {
        unsigned shift = big ? (width - i - 1) * 8 : i * 8;
        out.push_back(static_cast<uint8_t>(value >> shift));
    }
}

class Reader {
public:
    explicit Reader(const Bytes &data) : data_(data) {}
    uint64_t number(unsigned width, bool big = false)
    {
        uint64_t value = 0;
        for (unsigned i = 0; i < width; ++i) {
            unsigned shift = big ? (width - i - 1) * 8 : i * 8;
            value |= uint64_t(data_.at(position_++)) << shift;
        }
        return value;
    }
    Bytes take(std::size_t count)
    {
        if (count > remaining()) throw std::out_of_range("Truncated field");
        Bytes result(data_.begin() + position_, data_.begin() + position_ + count);
        position_ += count;
        return result;
    }
    std::size_t remaining() const { return data_.size() - position_; }
private:
    const Bytes &data_;
    std::size_t position_ = 0;
};

inline void packed(Bytes &out, uint32_t value)
{
    do {
        uint8_t byte = value & 127;
        value >>= 7;
        out.push_back(byte | (value ? 128 : 0));
    } while (value);
}

inline uint32_t unpack(Reader &reader)
{
    uint32_t value = 0;
    for (unsigned shift = 0; shift < 35; shift += 7) {
        auto byte = reader.number(1);
        if (shift == 28 && byte > 15) throw std::out_of_range("Packed integer overflow");
        value |= (byte & 127) << shift;
        if (!(byte & 128)) return value;
    }
    throw std::out_of_range("Packed integer overflow");
}

inline uint16_t fcs(const Bytes &data)
{
    uint16_t value = 0xffff;
    for (auto byte : data) {
        value ^= byte;
        for (int i = 0; i < 8; ++i)
            value = (value >> 1) ^ ((value & 1) ? 0x8408 : 0);
    }
    return value;
}

inline Bytes hdlc(Bytes data)
{
    number(data, uint16_t(~fcs(data)), 2);
    Bytes wire{0x7e};
    for (auto byte : data) {
        if (byte == 0x7e || byte == 0x7d || byte == 0x11 || byte == 0x13 || byte == 0xf8) {
            wire.push_back(0x7d);
            wire.push_back(byte ^ 0x20);
        } else {
            wire.push_back(byte);
        }
    }
    wire.push_back(0x7e);
    return wire;
}

class HdlcDecoder {
public:
    template<class Deliver>
    void accept(uint8_t byte, Deliver deliver)
    {
        if (byte == 0x7e) {
            if (buffer_.size() >= 2 && !escape_ && fcs(buffer_) == 0xf0b8) {
                buffer_.resize(buffer_.size() - 2);
                deliver(buffer_);
            }
            buffer_.clear();
            escape_ = false;
            overflow_ = false;
        } else if (!overflow_) {
            consume(byte);
        }
    }
private:
    void consume(uint8_t byte)
    {
        if (escape_) {
            buffer_.push_back(byte ^ 0x20);
            escape_ = false;
        } else if (byte == 0x7d) {
            escape_ = true;
        } else {
            buffer_.push_back(byte);
        }
        if (buffer_.size() > 2048) {
            buffer_.clear();
            overflow_ = true;
        }
    }
    Bytes buffer_;
    bool escape_ = false;
    bool overflow_ = false;
};

inline uint16_t crc(const Bytes &data)
{
    uint16_t value = 0xffff;
    for (auto byte : data) {
        value ^= uint16_t(byte) << 8;
        for (int i = 0; i < 8; ++i)
            value = (value << 1) ^ ((value & 0x8000) ? 0x1021 : 0);
    }
    return value;
}
}
