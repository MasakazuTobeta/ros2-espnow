#pragma once
#include "../../firmware/common/network_core.hpp"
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
        fd_ = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) throw std::runtime_error("Cannot open " + path);
        termios settings{};
        if (tcgetattr(fd_, &settings)) throw std::runtime_error("tcgetattr failed");
        cfmakeraw(&settings);
        if (tcsetattr(fd_, TCSANOW, &settings)) throw std::runtime_error("tcsetattr failed");
        tcflush(fd_, TCIOFLUSH);
    }
    ~Link() { close(fd_); }
    void reconnect()
    {
        close(fd_);
        fd_ = open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) throw std::runtime_error("Serial reconnect failed");
        termios settings{};
        if (tcgetattr(fd_, &settings)) throw std::runtime_error("tcgetattr failed");
        cfmakeraw(&settings);
        if (tcsetattr(fd_, TCSANOW, &settings)) throw std::runtime_error("tcsetattr failed");
        tcflush(fd_, TCIOFLUSH);
        queue_.clear();
        output_.clear();
        waiting_ = false;
        mac.clear();
        decoder_ = bridge::HdlcDecoder();
        command(2, bridge::info_property);
    }
    void command(uint32_t command, uint32_t property, Bytes value = {})
    {
        if (queue_.size() >= 256) throw std::runtime_error("USB command queue full");
        queue_.push_back({command, property, std::move(value)});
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
    std::function<void()> ready;
private:
    struct Command { uint32_t code, property; Bytes value; };
    void start()
    {
        auto command = queue_.front();
        queue_.pop_front();
        tid_ = tid_ % 15 + 1;
        Bytes message{uint8_t(0x80 | tid_)};
        bridge::packed(message, command.code);
        bridge::packed(message, command.property);
        message.insert(message.end(), command.value.begin(), command.value.end());
        output_ = bridge::hdlc(message);
        waiting_ = true;
        deadline_ = milliseconds() + 2000;
    }
    void flush()
    {
        if (output_.empty()) return;
        auto count = write(fd_, output_.data(), output_.size());
        if (count > 0) output_.erase(output_.begin(), output_.begin() + count);
    }
    void receive(const Bytes &message)
    {
        try {
            bridge::Reader reader(message);
            auto header = reader.number(1);
            auto command = bridge::unpack(reader);
            auto property = bridge::unpack(reader);
            auto value = reader.take(reader.remaining());
            if ((header & 15) == tid_) waiting_ = false;
            if (command != 6) return;
            dispatch(property, value);
        } catch (const std::out_of_range &) {
            throw std::runtime_error("Malformed Spinel response");
        }
    }
    void dispatch(uint32_t property, const Bytes &value)
    {
            if (property == 0 && !value.empty() && value[0])
                throw std::runtime_error("ESP32 LAST_STATUS " + std::to_string(value[0]));
            if (property == bridge::info_property) {
                bridge::Reader info(value);
                if (info.number(2) != 1) throw std::runtime_error("Unsupported profile");
                mac = info.take(6);
                if (ready) ready();
            }
            if (property == bridge::stream_property && incoming) incoming(value);
    }
    std::string path_;
    int fd_;
    bridge::HdlcDecoder decoder_;
    std::deque<Command> queue_;
    Bytes output_;
    uint8_t tid_ = 0;
    bool waiting_ = false;
    uint64_t deadline_ = 0;
};
}
