#include "../esp_now/common/serial_frame.hpp"
#include "../esp_now/common/spinel_application.hpp"
#include <memory>
#include <chrono>
#include <climits>
#include <yaml-cpp/yaml.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <unistd.h>
#include <algorithm>
#include <array>
#include <deque>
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
    explicit Emulator(const std::string &path)
    {
        auto config = YAML::LoadFile(path);
        local_ = endpoint(config["bind"].as<std::string>());
        peers_ = read_peers(config);
        socket_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
        if (socket_ < 0 || bind(socket_, reinterpret_cast<sockaddr *>(&local_), sizeof(local_)))
            throw std::runtime_error("UDP bind failed");
        char tty[128];
        termios settings{};
        cfmakeraw(&settings);
        if (openpty(&master_, &slave_, tty, &settings, nullptr))
            throw std::runtime_error("PTY creation failed");
        fcntl(master_, F_SETFL, O_NONBLOCK);
        setup_spinel(config);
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
        if (spinel_) run_spinel();
        else run_legacy();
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

    void apply_peers(std::vector<sockaddr_in> peers)
    {
        if (std::equal(peers.begin(), peers.end(), peers_.begin(), peers_.end(), same)) return;
        peers_.swap(peers);
        ++peer_revision_;
        for (auto it = routes_.begin(); it != routes_.end();) {
            if (has_endpoint(peers_, it->second)) { ++it; continue; }
            spinel_->network().forget_transport_peer(it->first);
            it = routes_.erase(it);
        }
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
        auto peers = peers_;
        auto position = std::find_if(peers.begin(), peers.end(),
                                     [&](const auto &entry) { return same(entry, peer); });
        if (operation == 1 && position == peers.end()) peers.push_back(peer);
        if (operation == 2 && position != peers.end()) peers.erase(position);
        apply_peers(std::move(peers));
        return 0;
    }

    static uint64_t now_ms()
    {
        const auto now = std::chrono::steady_clock::now().time_since_epoch();
        return std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
    }

    int spinel_timeout() const
    {
        const auto deadline = spinel_->next_deadline();
        if (deadline == UINT64_MAX) return -1;
        const auto now = now_ms();
        return deadline <= now ? 0 : int(std::min<uint64_t>(deadline - now, INT_MAX));
    }

    void run_spinel()
    {
        for (;;) {
            const auto ready = poll_io(spinel_->has_output(), spinel_timeout());
            spinel_->step(now_ms,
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

    void run_legacy()
    {
        for (;;) {
            const auto ready = poll_io(!out_.empty(), 10);
            if (ready.serial & POLLIN) read_legacy_serial();
            if (ready.udp & POLLIN) read_datagram([&](const auto &, bridge::ByteView wire) {
                if (!queue(bridge::encode(wire.data(), wire.size())))
                    std::cerr << "Serial queue full, dropping frame\n";
            });
            if (ready.serial & POLLOUT) write_legacy_serial();
        }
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

    void setup_spinel(const YAML::Node &config)
    {
        auto protocol = config["protocol"].as<std::string>("legacy");
        if (protocol == "legacy") return;
        if (protocol != "spinel") throw std::runtime_error("Unknown protocol");
        spinel_ = std::make_unique<bridge::SpinelApplication>(
            parse_mac(config["mac"].as<std::string>()),
            [this](const auto &destination, const auto &wire) {
                return send_radio(destination, wire);
            }, false, bridge::native_peer_capacity);
        spinel_->network().transport_peers = [this](bool edit, auto request, auto &value) {
            return edit ? edit_peer_endpoint(request) : peer_page(request, value);
        };
    }

    void read_legacy_serial()
    {
        std::array<uint8_t, 4096> buffer{};
        const auto size = read(master_, buffer.data(), buffer.size());
        for (ssize_t i = 0; i < size; ++i)
            parser_.accept(buffer[i], [this](const auto &data) {
                send_radio(bridge::broadcast, data);
            });
    }

    bool queue(bridge::Bytes frame)
    {
        if (out_.size() >= 50) return false;
        out_.push_back(std::move(frame));
        return true;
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

    template<class Deliver>
    bool read_datagram(Deliver deliver)
    {
        std::array<uint8_t, bridge::payload_limit + 1> buffer{};
        sockaddr_in source{};
        socklen_t length = sizeof(source);
        const auto size = recvfrom(socket_, buffer.data(), buffer.size(), 0,
                                   reinterpret_cast<sockaddr *>(&source), &length);
        if (size < 0) return false;
        if (size <= ssize_t(bridge::payload_limit) && has_endpoint(peers_, source))
            deliver(source, bridge::ByteView(buffer.data(), size));
        return true;
    }

    void read_radio(bridge::NetworkCore &core)
    {
        auto deliver = [&](const sockaddr_in &source, bridge::ByteView wire) {
            if (wire.size() > bridge::radio_frame_limit) return;
            try {
                const auto frame = bridge::parse_radio(wire);
                if (core.receive_frame(frame, wire)) routes_[frame.source] = source;
            } catch (const std::out_of_range &) {
                core.receive_drops(1);
                std::cerr << "Invalid radio frame\n";
            }
        };
        for (unsigned i = 0; i < bridge::radio_receive_batch; ++i)
            if (!read_datagram(deliver)) break;
    }

    void write_legacy_serial()
    {
        auto &frame = out_.front();
        const auto count = write(master_, frame.data() + offset_, frame.size() - offset_);
        if (count <= 0) return;
        offset_ += count;
        if (offset_ == frame.size()) {
            out_.pop_front();
            offset_ = 0;
        }
    }

    sockaddr_in local_{};
    int socket_ = -1, master_ = -1, slave_ = -1;
    bridge::Decoder parser_;
    std::unique_ptr<bridge::SpinelApplication> spinel_;
    std::map<bridge::Bytes, sockaddr_in> routes_;
    std::vector<sockaddr_in> peers_;
    uint32_t peer_revision_ = 0;
    std::deque<std::vector<uint8_t>> out_;
    std::size_t offset_ = 0;
};

int main(int argc, char **argv)
{
    try {
        if (argc != 2) throw std::runtime_error("Usage: udp-now config.yaml");
        Emulator emulator(argv[1]);
        emulator.run();
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
