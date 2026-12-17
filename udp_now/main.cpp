#include "../esp_now/common/spinel_application.hpp"
#include <map>
#include <chrono>
#include <cstring>
#include <climits>
#include <yaml-cpp/yaml.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <unistd.h>
#include <algorithm>
#include <array>
#include <sstream>
#include <iostream>
#include <stdexcept>
#include <string>

sockaddr_in endpoint(const std::string &text)
{
    const auto split = text.rfind(':');
    if (split == std::string::npos) throw std::runtime_error("Expected IPv4:port");
    const auto port_text = text.substr(split + 1);
    std::size_t consumed = 0;
    const auto port = std::stoi(port_text, &consumed);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    if (consumed != port_text.size() || port < 1 || port > 65535 ||
        inet_pton(AF_INET, text.substr(0, split).c_str(), &address.sin_addr) != 1)
        throw std::runtime_error("Invalid IPv4 endpoint");
    address.sin_port = htons(port);
    return address;
}

bool same(const sockaddr_in &a, const sockaddr_in &b)
{
    return a.sin_port == b.sin_port && a.sin_addr.s_addr == b.sin_addr.s_addr;
}

class Emulator {
public:
    explicit Emulator(const YAML::Node &config)
        : spinel_(parse_mac(config["mac"].as<std::string>()),
                  [this](const auto &mac, const auto &wire) { return send_radio(mac, wire); },
                  false, bridge::native_peer_capacity)
    {
        if (config["protocol"].as<std::string>("spinel") != "spinel")
            throw std::runtime_error("Expected protocol: spinel");
        local_ = endpoint(config["bind"].as<std::string>());
        peers_ = read_peers(config);
        socket_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
        if (socket_ < 0 || bind(socket_, reinterpret_cast<sockaddr *>(&local_), sizeof(local_)))
            throw std::runtime_error("UDP bind failed");
        const int enabled = 1;
        if (setsockopt(socket_, IPPROTO_IP, IP_PKTINFO, &enabled, sizeof(enabled)))
            throw std::runtime_error("Cannot inspect UDP destination");
        char tty[128];
        termios settings{};
        cfmakeraw(&settings);
        if (openpty(&master_, &slave_, tty, &settings, nullptr))
            throw std::runtime_error("PTY creation failed");
        fcntl(master_, F_SETFL, O_NONBLOCK);
        spinel_.network().transport_peers = [this](bool edit, auto request, auto &value) {
            return edit ? edit_peer_endpoint(request) : peer_page(request, value);
        };
        std::cout << tty << std::endl;
    }

    ~Emulator()
    {
        close(master_);
        close(slave_);
        close(socket_);
    }

    void run()
    {
        for (;;) {
            const auto ready = poll_io(spinel_.has_output(), spinel_timeout());
            spinel_.step(now_ms,
                [&](uint8_t *data, size_t size) -> ssize_t {
                    if (!(ready.serial & POLLIN)) return 0;
                    return read(master_, data, size);
                },
                [&](bridge::NetworkCore &core) {
                    if (ready.udp & POLLIN) read_radio(core);
                },
                [&](const uint8_t *data, size_t size) { return write(master_, data, size); });
        }
    }

private:
    struct Ready { short serial, udp; };

    Ready poll_io(bool output_pending, int timeout)
    {
        const short serial_events = POLLIN | (output_pending ? POLLOUT : 0);
        pollfd fds[] = {{master_, serial_events, 0}, {socket_, POLLIN, 0}};
        if (poll(fds, 2, timeout) < 0) throw std::runtime_error("poll failed");
        return {fds[0].revents, fds[1].revents};
    }

    std::vector<sockaddr_in> read_peers(const YAML::Node &config) const
    {
        const auto entries = config["peers"];
        if (entries && !entries.IsSequence()) throw std::runtime_error("Expected a peers list");
        std::vector<sockaddr_in> peers;
        for (const auto &item : entries) {
            auto peer = endpoint(item.as<std::string>());
            if (same(peer, local_)) throw std::runtime_error("Self peer");
            if (has_endpoint(peers, peer)) throw std::runtime_error("Duplicate peer");
            peers.push_back(peer);
        }
        return peers;
    }

    void remove_routes(const sockaddr_in &peer)
    {
        bridge::erase_entries(routes_, [&](const auto &route) {
            if (!same(route.second, peer)) return false;
            spinel_.network().forget_transport_peer(route.first);
            return true;
        });
    }

    unsigned peer_page(bridge::ByteView request, bridge::Bytes &value) const
    {
        std::size_t offset = 0;
        if (!request.empty()) {
            bridge::Reader reader(request);
            if (reader.number(4) != peer_revision_) return 12;
            offset = reader.number(4);
            if (reader.remaining() || offset >= peers_.size()) return 3;
        }
        bridge::number(value, peer_revision_, 4);
        bridge::number(value, peers_.size(), 4);
        const auto end = std::min(offset + bridge::transport_peer_page_size, peers_.size());
        for (; offset < end; ++offset) {
            bridge::number(value, ntohl(peers_[offset].sin_addr.s_addr), 4, true);
            bridge::number(value, ntohs(peers_[offset].sin_port), 2, true);
        }
        return 0;
    }

    unsigned edit_peer_endpoint(bridge::ByteView request)
    {
        if (request.size() != 1 + bridge::ipv4_endpoint_size) return 3;
        bridge::Reader reader(request);
        const auto operation = reader.number(1);
        sockaddr_in peer{};
        peer.sin_family = AF_INET;
        peer.sin_addr.s_addr = htonl(reader.number(4, true));
        peer.sin_port = htons(reader.number(2, true));
        if ((operation != 1 && operation != 2) || !peer.sin_port || same(peer, local_)) return 3;
        auto position = std::find_if(peers_.begin(), peers_.end(),
                                     [&](const auto &entry) { return same(entry, peer); });
        if (operation == 1) {
            if (position != peers_.end()) return 0;
            peers_.push_back(peer);
        } else {
            if (position == peers_.end()) return 0;
            peers_.erase(position);
            remove_routes(peer);
        }
        ++peer_revision_;
        return 0;
    }

    static uint64_t now_ms()
    {
        const auto now = std::chrono::steady_clock::now().time_since_epoch();
        return std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
    }

    int spinel_timeout() const
    {
        const auto deadline = spinel_.next_deadline();
        if (deadline == UINT64_MAX) return -1;
        const auto now = now_ms();
        return deadline <= now ? 0 : int(std::min<uint64_t>(deadline - now, INT_MAX));
    }

    static bool has_endpoint(const std::vector<sockaddr_in> &peers, const sockaddr_in &address)
    {
        return std::any_of(peers.begin(), peers.end(),
                           [&](const auto &peer) { return same(peer, address); });
    }

    static bridge::Bytes parse_mac(const std::string &text)
    {
        bridge::Bytes mac;
        std::istringstream input(text);
        std::string part;
        while (std::getline(input, part, ':')) {
            std::size_t used = 0;
            auto value = std::stoul(part, &used, 16);
            if (part.size() != 2 || used != 2 || value > 255)
                throw std::runtime_error("Invalid MAC");
            mac.push_back(value);
        }
        if (mac.size() != 6) throw std::runtime_error("Invalid MAC length");
        return mac;
    }

    bool send_radio(const bridge::Bytes &destination, const bridge::Bytes &wire)
    {
        if (destination != bridge::broadcast) {
            auto found = routes_.find(destination);
            if (found == routes_.end()) return false;
            return send_endpoint(found->second, wire);
        }
        bool success = true;
        for (const auto &peer : peers_) success = send_endpoint(peer, wire) && success;
        return success;
    }

    bool send_endpoint(const sockaddr_in &peer, const bridge::Bytes &wire)
    {
        return sendto(socket_, wire.data(), wire.size(), 0,
                      reinterpret_cast<const sockaddr *>(&peer), sizeof(peer)) ==
               ssize_t(wire.size());
    }

    // Linux reports the packet destination and the local address separately
    // for broadcasts and multicast. Missing metadata must never admit data.
    static bool individual_destination(msghdr &message)
    {
        for (auto *c = CMSG_FIRSTHDR(&message); c; c = CMSG_NXTHDR(&message, c)) {
            if (c->cmsg_level != IPPROTO_IP || c->cmsg_type != IP_PKTINFO) continue;
            in_pktinfo info{};
            std::memcpy(&info, CMSG_DATA(c), sizeof(info));
            return info.ipi_addr.s_addr == info.ipi_spec_dst.s_addr;
        }
        return false;
    }

    void read_radio(bridge::NetworkCore &core)
    {
        std::array<uint8_t, bridge::radio_frame_limit + 1> buffer;
        for (unsigned i = 0; i < bridge::radio_receive_batch; ++i) {
            sockaddr_in source{};
            alignas(cmsghdr) char control[CMSG_SPACE(sizeof(in_pktinfo))];
            iovec data{buffer.data(), buffer.size()};
            msghdr message{&source, sizeof(source), &data, 1, control, sizeof(control), 0};
            const auto size = recvmsg(socket_, &message, 0);
            if (size < 0) break;
            if (size > ssize_t(bridge::radio_frame_limit) || !has_endpoint(peers_, source)) continue;
            const bridge::ByteView wire(buffer.data(), size);
            try {
                const auto frame = bridge::parse_radio(wire);
                // UDP fan-out sends identical datagrams without a destination MAC.
                const auto delivery = frame.function == bridge::advertisement_code || !individual_destination(message)
                    ? bridge::Delivery::broadcast : bridge::Delivery::unicast;
                if (core.receive_frame(frame, wire, delivery)) routes_[frame.source] = source;
            } catch (const std::out_of_range &) {
                core.receive_drops(1);
                std::cerr << "Invalid radio frame\n";
            }
        }
    }

    bridge::SpinelApplication spinel_;
    sockaddr_in local_{};
    int socket_ = -1, master_ = -1, slave_ = -1;
    std::map<bridge::Bytes, sockaddr_in> routes_;
    std::vector<sockaddr_in> peers_;
    uint32_t peer_revision_ = 0;
};

int main(int argc, char **argv)
{
    try {
        if (argc != 2) throw std::runtime_error("Usage: udp-now config.yaml");
        Emulator emulator(YAML::LoadFile(argv[1]));
        emulator.run();
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
