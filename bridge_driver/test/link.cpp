#include "../src/link.hpp"
#include <pty.h>
#include <poll.h>
#include <stdexcept>

void require(bool condition)
{
    if (!condition) throw std::runtime_error("Link scheduling regression");
}

int main()
{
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
