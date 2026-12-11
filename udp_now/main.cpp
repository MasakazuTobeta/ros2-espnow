#include "../esp_now/common/serial_frame.hpp"
#include "../esp_now/common/network_core.hpp"
#include <memory>
#include <chrono>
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
    explicit Emulator(const YAML::Node &config)
    {
        auto local = endpoint(config["bind"].as<std::string>());
        for (const auto &item : config["peers"]) {
            auto peer = endpoint(item.as<std::string>());
            if (same(peer, local)) throw std::runtime_error("Self peer");
            if (has_endpoint(peer)) throw std::runtime_error("Duplicate peer");
            peers_.push_back(peer);
        }
        socket_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
        if (socket_ < 0 || bind(socket_, reinterpret_cast<sockaddr *>(&local), sizeof(local)))
            throw std::runtime_error("UDP bind failed");
        char path[128];
        termios settings{};
        cfmakeraw(&settings);
        if (openpty(&master_, &slave_, path, &settings, nullptr))
            throw std::runtime_error("PTY creation failed");
        fcntl(master_, F_SETFL, O_NONBLOCK);
        setup_core(config);
        std::cout << path << std::endl;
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
            pollfd fds[] = {{master_, short(POLLIN | (out_.empty() ? 0 : POLLOUT)), 0},
                            {socket_, POLLIN, 0}};
            if (poll(fds, 2, 10) < 0) throw std::runtime_error("poll failed");
            if (core_) {
                auto now = std::chrono::steady_clock::now().time_since_epoch();
                core_->tick(std::chrono::duration_cast<std::chrono::milliseconds>(now).count());
            }
            if (fds[0].revents & POLLIN) read_serial();
            if (fds[1].revents & POLLIN) read_udp();
            if (fds[0].revents & POLLOUT) write_serial();
        }
    }

private:
    bool has_endpoint(const sockaddr_in &address) const
    {
        return std::any_of(peers_.begin(), peers_.end(),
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

    void setup_core(const YAML::Node &config)
    {
        auto protocol = config["protocol"].as<std::string>("legacy");
        if (protocol == "legacy") return;
        if (protocol != "spinel") throw std::runtime_error("Unknown protocol");
        core_ = std::make_unique<bridge::NetworkCore>(
            parse_mac(config["mac"].as<std::string>()),
            [this](const auto &destination, const auto &wire) {
                return send_radio(destination, wire);
            },
            [this](const auto &message) {
                // Keep one slot for the host's single outstanding transaction.
                if (message.front() & 15) {
                    if (out_.size() >= 50) return false;
                    out_.insert(out_.begin() + (offset_ ? 1 : 0), bridge::hdlc(message));
                    return true;
                }
                if (out_.size() >= 49) return false;
                return queue(bridge::hdlc(message));
            });
    }

    void read_serial()
    {
        std::array<uint8_t, 4096> buffer{};
        const auto size = read(master_, buffer.data(), buffer.size());
        for (ssize_t i = 0; i < size; ++i) {
            if (core_)
                hdlc_.accept(buffer[i], [this](const auto &data) { core_->usb(data); });
            else
                parser_.accept(buffer[i], [this](const auto &data) {
                    send_radio(bridge::broadcast, data);
                });
        }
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

    void read_udp()
    {
        std::array<uint8_t, bridge::payload_limit + 1> buffer{};
        sockaddr_in source{};
        socklen_t length = sizeof(source);
        const auto size = recvfrom(socket_, buffer.data(), buffer.size(), 0,
                                   reinterpret_cast<sockaddr *>(&source), &length);
        if (size < 0 || size > ssize_t(bridge::payload_limit)) return;
        if (!has_endpoint(source)) return;
        bridge::Bytes wire(buffer.begin(), buffer.begin() + size);
        if (core_) {
            try {
                auto frame = bridge::parse_radio(wire);
                routes_[frame.source] = source;
                core_->receive(frame.source, wire);
            } catch (const std::out_of_range &) {
                std::cerr << "Invalid radio frame\n";
            }
        } else if (!queue(bridge::encode(wire.data(), wire.size()))) {
            std::cerr << "Serial queue full, dropping frame\n";
        }
    }

    void write_serial()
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

    int socket_ = -1, master_ = -1, slave_ = -1;
    bridge::Decoder parser_;
    bridge::HdlcDecoder hdlc_;
    std::unique_ptr<bridge::NetworkCore> core_;
    std::map<bridge::Bytes, sockaddr_in> routes_;
    std::vector<sockaddr_in> peers_;
    std::deque<std::vector<uint8_t>> out_;
    std::size_t offset_ = 0;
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
