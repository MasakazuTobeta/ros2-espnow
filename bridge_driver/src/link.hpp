#pragma once
#include "../../esp_now/common/network_core.hpp"
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <deque>
#include <chrono>
#include <functional>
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
    std::function<void(const Bytes &)> incoming;
    explicit Link(const std::string &path) : path_(path)
    {
        try { open_port(); }
        catch (const std::runtime_error &) { /* Keep the node available for status/recovery. */ }
    }
    bool is_open() const { return fd_ >= 0; }
    ~Link() { close(fd_); }
    const std::string &path() const { return path_; }
    void suspend()
    {
        close(fd_);
        fd_ = -1;
        queue_.clear();
        output_.clear();
        waiting_ = false;
        mac.clear();
        decoder_ = bridge::HdlcDecoder();
    }
    void reconnect()
    {
        close(fd_);
        open_port();
        queue_.clear();
        output_.clear();
        waiting_ = false;
        mac.clear();
        decoder_ = bridge::HdlcDecoder();
        command(2, bridge::info_property);
    }
    bool full() const { return queue_.size() >= 256; }
    using Completion = std::function<void(unsigned)>;
    void command(uint32_t command, uint32_t property, Bytes value = {}, Completion done = {},
                 Bytes request_id = {}, uint64_t expires = 0)
    {
        if (full()) throw std::runtime_error("USB command queue full");
        queue_.push_back({command, property, std::move(value), std::move(done), std::move(request_id), expires});
    }
    bool cancel_unsent(const Bytes &id)
    {
        auto queued = std::find_if(queue_.begin(), queue_.end(),
            [&](const auto &command) { return command.request_id == id; });
        if (queued != queue_.end()) {
            queue_.erase(queued);
            return true;
        }
        if (!waiting_ || active_.request_id != id || started_) return false;
        output_.clear();
        waiting_ = false;
        return true;
    }
    void tick()
    {
        flush();
        uint8_t buffer[4096];
        auto count = read(fd_, buffer, sizeof(buffer));
        if (count == 0) throw std::runtime_error("Serial disconnected");
        for (ssize_t i = 0; i < count; ++i)
            decoder_.accept(buffer[i], [this](const auto &message) { receive(message); });
        if (waiting_ && milliseconds() > deadline_) throw std::runtime_error("USB timeout");
        if (!waiting_ && output_.empty() && !queue_.empty()) start();
    }
    Bytes mac;
    uint16_t profile_version = 0, radio_payload_limit = 0, peer_limit = 0;
    std::function<void()> ready;
private:
    void open_port()
    {
        fd_ = open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) throw std::runtime_error("Cannot open " + path_);
        termios settings{};
        if (tcgetattr(fd_, &settings) == 0) {
            cfmakeraw(&settings);
            if (tcsetattr(fd_, TCSANOW, &settings) == 0) {
                tcflush(fd_, TCIOFLUSH);
                return;
            }
        }
        close(fd_);
        fd_ = -1;
        throw std::runtime_error("Cannot configure " + path_);
    }
    struct Command { uint32_t code, property; Bytes value; Completion done; Bytes request_id; uint64_t expires; };
    Command active_{};
    void start()
    {
        active_ = std::move(queue_.front());
        const auto &command = active_;
        queue_.pop_front();
        tid_ = tid_ % 15 + 1;
        Bytes message{uint8_t(0x80 | tid_)};
        bridge::packed(message, command.code);
        bridge::packed(message, command.property);
        message.insert(message.end(), command.value.begin(), command.value.end());
        output_ = bridge::hdlc(message);
        started_ = false;
        waiting_ = true;
        deadline_ = milliseconds() + 2000;
    }
    void flush()
    {
        if (output_.empty()) return;
        if (!started_ && active_.expires && milliseconds() >= active_.expires) return;
        auto count = write(fd_, output_.data(), output_.size());
        if (count > 0) {
            started_ = true;
            output_.erase(output_.begin(), output_.begin() + count);
        }
    }
    void receive(const Bytes &message)
    {
        try {
            bridge::Reader reader(message);
            auto header = reader.number(1);
            auto command = bridge::unpack(reader);
            auto property = bridge::unpack(reader);
            auto value = reader.take(reader.remaining());
            if (header == 0x80 && command == 6) dispatch(property, value);
            if (header == (0x80u | tid_) && waiting_)
                complete(command, property, value);
        } catch (const std::out_of_range &) {
            throw std::runtime_error("Malformed Spinel response");
        }
    }
    bool matches(uint32_t command, uint32_t property, const Bytes &value) const
    {
        auto expected = active_.code < 4 ? 6u : active_.code + 3;
        return command == expected && property == active_.property &&
               (active_.code < 4 || value == active_.value);
    }
    void complete(uint32_t command, uint32_t property, const Bytes &value)
    {
        if (command == 6 && property == 0) {
            bridge::Reader reader(value);
            auto status = bridge::unpack(reader);
            if (!status && active_.code >= 4) return;
            if (active_.done) active_.done(status);
            else dispatch(property, value);
        } else {
            if (!matches(command, property, value)) return;
            if (active_.done) active_.done(0);
            else dispatch(property, value);
        }
        waiting_ = false;
    }
    void dispatch(uint32_t property, const Bytes &value)
    {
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
            if (property == bridge::stream_property && incoming) incoming(value);
    }
    std::string path_;
    int fd_ = -1;
    bridge::HdlcDecoder decoder_;
    std::deque<Command> queue_;
    Bytes output_;
    uint8_t tid_ = 0;
    bool started_ = false;
    bool waiting_ = false;
    uint64_t deadline_ = 0;
};
}
