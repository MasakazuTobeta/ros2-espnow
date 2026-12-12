#pragma once
#include "../../esp_now/common/radio.hpp"
#include <cerrno>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <deque>
#include <chrono>
#include <functional>
#include <algorithm>
#include <stdexcept>

namespace host {
using bridge::Bytes;
inline uint64_t milliseconds()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
class Link {
public:
    std::function<void(uint32_t, bridge::ByteView)> property_received;
    std::function<void(int)> watch;
    std::function<void(bool)> blocked;
    std::function<void(size_t, size_t)> pressure;
    static constexpr size_t queue_capacity = 256;
    int descriptor() const { return fd_; }
    explicit Link(const std::string &path) : path_(path)
    {
        try { open_port(); }
        catch (const std::runtime_error &) { /* Keep the node available for status/recovery. */ }
    }
    bool is_open() const { return fd_ >= 0; }
    ~Link() { close_port(); }
    const std::string &path() const { return path_; }
    void suspend()
    {
        close_port();
        queue_.clear();
        pressure_high_ = false;
        output_.clear();
        waiting_ = false;
        mac.clear();
        decoder_ = bridge::HdlcDecoder();
    }
    void reconnect()
    {
        close_port();
        open_port();
        queue_.clear();
        pressure_high_ = false;
        output_.clear();
        waiting_ = false;
        mac.clear();
        decoder_ = bridge::HdlcDecoder();
        command(2, bridge::info_property);
    }
    size_t queued_commands() const { return queue_.size(); }
    bool in_flight() const { return waiting_; }
    bool full() const { return queue_.size() >= queue_capacity; }
    using Completion = std::function<void(unsigned)>;
    void command(uint32_t command, uint32_t property, Bytes value = {}, Completion done = {},
                 Bytes request_id = {}, uint64_t expires = 0, uint8_t retry_ms = 0)
    {
        if (full()) throw std::runtime_error("USB command queue full");
        if (retry_ms) value.resize(value.size() + 5);
        queue_.push_back({command, property, std::move(value), std::move(done), std::move(request_id),
                          expires, retry_ms});
        check_pressure();
        if (is_open()) pump_output();
    }
    bool cancel_unsent(const Bytes &id)
    {
        auto queued = std::find_if(queue_.begin(), queue_.end(),
            [&](const auto &command) { return command.request_id == id; });
        if (queued != queue_.end()) {
            queue_.erase(queued);
            check_pressure();
            return true;
        }
        if (!waiting_ || active_.request_id != id || started_) return false;
        output_.clear();
        waiting_ = false;
        if (blocked) blocked(false);
        pump_output();
        return true;
    }
    void tick()
    {
        flush();
        uint8_t buffer[4096];
        auto count = read(fd_, buffer, sizeof(buffer));
        if (count == 0) throw std::runtime_error("Serial disconnected");
        if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
            throw std::runtime_error("Serial read failed");
        for (ssize_t i = 0; i < count; ++i)
            decoder_.accept(buffer[i], [this](const auto &message) { receive(message); });
        if (expired()) throw std::runtime_error("USB timeout");
        pump_output();
    }
    void check_timeout()
    {
        if (expired()) tick();
    }
    Bytes mac;
    uint16_t profile_version = 0, radio_payload_limit = 0, peer_limit = 0;
    std::function<void()> ready;
private:
    void check_pressure()
    {
        if (queue_.size() <= queue_capacity / 2) pressure_high_ = false;
        if (queue_.size() * 5 < queue_capacity * 4 || pressure_high_) return;
        pressure_high_ = true;
        if (pressure) pressure(queue_.size(), queue_capacity);
    }
    bool expired() const { return waiting_ && milliseconds() > deadline_; }
    void pump_output()
    {
        do {
            if (!waiting_ && output_.empty() && !queue_.empty()) start();
            flush();
        } while (!waiting_ && output_.empty() && !queue_.empty());
    }
    void close_port()
    {
        if (watch) watch(-1);
        close(fd_);
        fd_ = -1;
    }
    void open_port()
    {
        fd_ = open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) throw std::runtime_error("Cannot open " + path_);
        termios settings{};
        if (tcgetattr(fd_, &settings) == 0) {
            cfmakeraw(&settings);
            if (tcsetattr(fd_, TCSANOW, &settings) == 0) {
                tcflush(fd_, TCIOFLUSH);
                if (watch) watch(fd_);
                return;
            }
        }
        close(fd_);
        fd_ = -1;
        throw std::runtime_error("Cannot configure " + path_);
    }
    struct Command {
        uint32_t code, property;
        Bytes value;
        Completion done;
        Bytes request_id;
        uint64_t expires;
        uint8_t retry_ms;
    };
    Command active_{};
    void start()
    {
        active_ = std::move(queue_.front());
        queue_.pop_front();
        check_pressure();
        tid_ = tid_ % 15 + 1;
        started_ = false;
        waiting_ = true;
        deadline_ = milliseconds() + 2000;
        if (!active_.retry_ms) encode_active();
    }
    void encode_active()
    {
        Bytes message{uint8_t(0x80 | tid_)};
        bridge::packed(message, active_.code);
        bridge::packed(message, active_.property);
        output_ = bridge::hdlc(bridge::bytes_view(message), bridge::bytes_view(active_.value));
    }
    void encode_timed_topic(uint64_t now)
    {
        const auto remaining = std::min<uint64_t>(active_.expires - now, UINT32_MAX);
        auto trailer = active_.value.end() - 5;
        *trailer++ = active_.retry_ms;
        for (unsigned i = 0; i < 4; ++i) *trailer++ = uint8_t(remaining >> (8 * i));
        encode_active();
    }
    bool prepare_write()
    {
        if (started_ || !waiting_ || !active_.expires) return !output_.empty();
        const auto now = milliseconds();
        if (now >= active_.expires) {
            output_.clear();
            if (active_.done) active_.done(12);
            waiting_ = false;
            if (blocked) blocked(false);
            return false;
        }
        if (active_.retry_ms) encode_timed_topic(now);
        return !output_.empty();
    }
    void flush()
    {
        if (!prepare_write()) return;
        auto count = write(fd_, output_.data(), output_.size());
        if (count > 0) {
            started_ = true;
            output_.erase(output_.begin(), output_.begin() + count);
        }
        if (blocked) blocked(!output_.empty());
    }
    void receive(const Bytes &message)
    {
        try {
            bridge::Reader reader(message);
            auto header = reader.number(1);
            auto command = bridge::unpack(reader);
            auto property = bridge::unpack(reader);
            auto value = reader.take_view(reader.remaining());
            if (header == 0x80 && command == 6) dispatch(property, value);
            if (header == (0x80u | tid_) && waiting_)
                complete(command, property, value);
        } catch (const std::out_of_range &) {
            throw std::runtime_error("Malformed Spinel response");
        }
    }
    bool matches(uint32_t command, uint32_t property, bridge::ByteView value) const
    {
        auto expected = active_.code < 4 ? 6u : active_.code + 3;
        return command == expected && property == active_.property &&
               (active_.code < 4 || value == bridge::bytes_view(active_.value));
    }
    void complete(uint32_t command, uint32_t property, bridge::ByteView value)
    {
        if (command == 6 && property == 0) {
            bridge::Reader reader(value);
            auto status = bridge::unpack(reader);
            if (!status && active_.code >= 4) return;
            if (active_.done) active_.done(status);
            else dispatch(property, value);
        } else {
            if (!matches(command, property, value)) return;
            notify_get(property, value);
            if (active_.done) active_.done(0);
            else dispatch(property, value);
        }
        waiting_ = false;
    }
    void notify_get(uint32_t property, bridge::ByteView value)
    {
        if (active_.code == 2 && active_.done && property_received) property_received(property, value);
    }
    void dispatch(uint32_t property, bridge::ByteView value)
    {
            if (property_received) property_received(property, value);
            if (property == 0 && !value.empty() && value[0])
                throw std::runtime_error("ESP32 LAST_STATUS " + std::to_string(value[0]));
            if (property == bridge::info_property) {
                bridge::Reader info(value);
                profile_version = info.number(2);
                if (profile_version != 1) throw std::runtime_error("Unsupported profile");
                mac = info.take(6);
                radio_payload_limit = info.number(2);
                peer_limit = info.number(2);
                if (ready) ready();
            }
    }
    std::string path_;
    int fd_ = -1;
    bridge::HdlcDecoder decoder_;
    std::deque<Command> queue_;
    Bytes output_;
    uint8_t tid_ = 0;
    bool pressure_high_ = false;
    bool started_ = false;
    bool waiting_ = false;
    uint64_t deadline_ = 0;
};
}
