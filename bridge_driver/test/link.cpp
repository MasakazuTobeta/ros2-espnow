#include "../src/link.hpp"
#include <pty.h>
#include <poll.h>
#include <stdexcept>

void require(bool condition)
{
    if (!condition) throw std::runtime_error("Link scheduling regression");
}

void expired_send_does_not_stall_following_command()
{
    int master, slave;
    char path[128];
    require(openpty(&master, &slave, path, nullptr, nullptr) == 0);
    {
        host::Link link(path);
        bool completed = false;
        link.property_received = [](uint32_t, bridge::ByteView) {
            throw std::runtime_error("Command reply delivered as a notification");
        };
        link.command(2, bridge::info_property, {}, [&](unsigned status, bridge::ByteView value) {
            require(!status && value.size() == 12 && value[2] == 2);
            completed = true;
        });
        uint8_t bytes[128];
        pollfd port{master, POLLIN, 0};
        require(poll(&port, 1, 100) == 1);
        require(read(master, bytes, sizeof(bytes)) > 0);
        unsigned rejected = 0;
        link.command(3, bridge::stream_property, {1}, [&](unsigned status, bridge::ByteView value) {
            require(status == 12 && value.empty());
            ++rejected;
        }, bridge::Bytes(8, 1), host::milliseconds() - 1);
        link.command(2, bridge::info_property);
        bridge::Bytes reply{0x81};
        bridge::packed(reply, 6);
        bridge::packed(reply, bridge::info_property);
        bridge::number(reply, 1, 2);
        reply.insert(reply.end(), {2,0,0,0,0,1});
        bridge::number(reply, 1470, 2);
        bridge::number(reply, 19, 2);
        auto frame = bridge::hdlc(reply);
        require(write(master, frame.data(), frame.size()) == ssize_t(frame.size()));
        link.tick();
        require(completed && rejected == 1 && link.queued_commands() == 0 && link.in_flight());
        require(poll(&port, 1, 100) == 1);
        auto count = read(master, bytes, sizeof(bytes));
        bridge::HdlcDecoder decoder;
        std::vector<bridge::Bytes> received;
        for (ssize_t i = 0; i < count; ++i)
            decoder.accept(bytes[i], [&](const auto &message) { received.push_back(message); });
        require(received.size() == 1 && received.front().front() == 0x83);
    }
    close(slave);
    close(master);
}

int main()
{
    expired_send_does_not_stall_following_command();
    int master, slave;
    char path[128];
    require(openpty(&master, &slave, path, nullptr, nullptr) == 0);
    {
        host::Link link(path);
        link.command(2, bridge::info_property);
        bridge::Bytes id(8, 1);
        link.command(3, bridge::stream_property, {1}, {}, id);
        require(link.cancel_unsent(id));
        // The callback submits immediately, before any periodic tick.
        pollfd port{master, POLLIN, 0};
        require(poll(&port, 1, 100) == 1);
        bridge::Bytes received;
        bridge::HdlcDecoder decoder;
        uint8_t data[128];
        auto count = read(master, data, sizeof(data));
        for (ssize_t i = 0; i < count; ++i)
            decoder.accept(data[i], [&](const auto &message) { received = message; });
        bridge::Bytes expected{0x81};
        bridge::packed(expected, 2);
        bridge::packed(expected, bridge::info_property);
        require(received == expected);
        link.tick();
        require(poll(&port, 1, 20) == 0);

        int warnings = 0;
        link.pressure = [&](size_t used, size_t capacity) {
            require(used == 205 && capacity == 256);
            ++warnings;
        };
        for (size_t i = 0; i < 204; ++i)
            link.command(3, bridge::stream_property, {1}, {}, id);
        require(warnings == 0);
        for (size_t i = 204; i < 256; ++i)
            link.command(3, bridge::stream_property, {1}, {}, id);
        require(warnings == 1 && link.full());
        for (size_t i = 0; i < 128; ++i) require(link.cancel_unsent(id));
        for (size_t i = 128; i < 205; ++i)
            link.command(3, bridge::stream_property, {1}, {}, id);
        require(warnings == 2);
    }
    close(slave);
    close(master);
}
