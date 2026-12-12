#pragma once

#include "network_core.hpp"
#include "serial_output.hpp"

namespace bridge {
inline constexpr unsigned radio_receive_batch = 8;

// Platform callbacks supply nonblocking I/O and a monotonic clock in milliseconds.
class SpinelApplication {
public:
    SpinelApplication(Bytes mac, NetworkCore::Radio radio, bool async_radio, uint16_t peer_capacity)
        : core_(std::move(mac), std::move(radio),
                [this](const Bytes &data) { return output_.push(data); },
                async_radio, peer_capacity) {}

    SpinelApplication(const SpinelApplication &) = delete;
    SpinelApplication &operator=(const SpinelApplication &) = delete;

    NetworkCore &network() { return core_; }
    uint64_t next_deadline() const { return core_.next_deadline(); }
    bool has_output() const { return !output_.empty(); }

    template<class Clock, class Read, class PollRadio, class Write>
    bool step(Clock now, Read read, PollRadio poll_radio, Write write)
    {
        core_.update_time(now());
        read_input(read);
        poll_radio(core_);
        core_.tick(now());
        return output_.write(write);
    }

private:
    template<class Read>
    void read_input(Read read)
    {
        uint8_t bytes[1024];
        for (unsigned batch = 0; batch < 4; ++batch) {
            const auto count = read(bytes, sizeof(bytes));
            if (count <= 0) break;
            for (size_t i = 0; i < size_t(count); ++i)
                decoder_.accept(bytes[i], [this](const auto &data) { core_.usb(data); });
        }
    }

    HdlcDecoder decoder_;
    SerialOutput output_;
    NetworkCore core_;
};
}
