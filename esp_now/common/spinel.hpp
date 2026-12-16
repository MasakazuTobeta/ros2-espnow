#pragma once

#ifdef ESP_PLATFORM
#include "esp_rom_crc.h"
#endif
#include <cstdint>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace bridge {
using Bytes = std::vector<uint8_t>;
using ByteView = std::basic_string_view<uint8_t>;

inline ByteView bytes_view(const Bytes &bytes)
{
    return {bytes.data(), bytes.size()};
}

inline void number(Bytes &out, uint64_t value, unsigned width, bool big = false)
{
    for (unsigned i = 0; i < width; ++i) {
        unsigned shift = big ? (width - i - 1) * 8 : i * 8;
        out.push_back(static_cast<uint8_t>(value >> shift));
    }
}

class Reader {
public:
    explicit Reader(ByteView data) : data_(data) {}
    explicit Reader(const Bytes &data) : Reader(bytes_view(data)) {}
    Reader(Bytes &&) = delete;
    uint64_t number(unsigned width, bool big = false)
    {
        uint64_t value = 0;
        for (unsigned i = 0; i < width; ++i) {
            unsigned shift = big ? (width - i - 1) * 8 : i * 8;
            value |= uint64_t(data_.at(position_++)) << shift;
        }
        return value;
    }
    ByteView take_view(std::size_t count)
    {
        if (count > remaining()) throw std::out_of_range("Truncated field");
        auto result = data_.substr(position_, count);
        position_ += count;
        return result;
    }
    Bytes take(std::size_t count)
    {
        auto view = take_view(count);
        return Bytes(view.begin(), view.end());
    }
    std::size_t remaining() const { return data_.size() - position_; }
private:
    ByteView data_;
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

inline uint16_t fcs(ByteView data, uint16_t value = 0xffff)
{
#ifdef ESP_PLATFORM
    if (data.empty()) return value;
    // ROM complements both the initial state and the returned state.
    return uint16_t(~esp_rom_crc16_le(uint16_t(~value), data.data(), data.size()));
#else
    for (auto byte : data) {
        value ^= byte;
        for (int i = 0; i < 8; ++i)
            value = (value >> 1) ^ ((value & 1) ? 0x8408 : 0);
    }
    return value;
#endif
}

inline uint16_t fcs(const Bytes &data)
{
    return fcs(bytes_view(data));
}

inline Bytes hdlc(ByteView prefix, ByteView body = {})
{
    const uint16_t checksum = ~fcs(body, fcs(prefix));
    Bytes wire;
    wire.reserve(prefix.size() + body.size() + 4);
    wire.push_back(0x7e);
    auto escape = [&](uint8_t byte) {
        if (byte == 0x7e || byte == 0x7d || byte == 0x11 || byte == 0x13 || byte == 0xf8) {
            wire.push_back(0x7d);
            byte ^= 0x20;
        }
        wire.push_back(byte);
    };
    for (auto byte : prefix) escape(byte);
    for (auto byte : body) escape(byte);
    escape(uint8_t(checksum));
    escape(uint8_t(checksum >> 8));
    wire.push_back(0x7e);
    return wire;
}

inline Bytes hdlc(const Bytes &data)
{
    return hdlc(bytes_view(data));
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

inline uint16_t crc(ByteView data)
{
#ifdef ESP_PLATFORM
    if (data.empty()) return 0xffff;
    return uint16_t(~esp_rom_crc16_be(0, data.data(), data.size()));
#else
    uint16_t value = 0xffff;
    for (auto byte : data) {
        value ^= uint16_t(byte) << 8;
        for (int i = 0; i < 8; ++i)
            value = (value << 1) ^ ((value & 0x8000) ? 0x1021 : 0);
    }
    return value;
#endif
}
inline uint16_t crc(const Bytes &data)
{
    return crc(bytes_view(data));
}
}
