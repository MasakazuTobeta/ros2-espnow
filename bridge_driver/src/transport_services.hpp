#pragma once

#include "link.hpp"
#include <arpa/inet.h>
#include <charconv>
#include <optional>
#include <iomanip>
#include <sstream>
#include <filesystem>
#include <sys/stat.h>
#include <nlohmann/json.hpp>
#include <utility>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace host {

inline std::string mac_text(bridge::ByteView address)
{
    std::ostringstream mac;
    for (auto byte : address) {
        if (mac.tellp() > 0) mac << ':';
        mac << std::hex << std::setw(2) << std::setfill('0') << unsigned(byte);
    }
    return mac.str();
}

class TransportServices {
public:
    TransportServices(rclcpp::Node &node, Link &link, std::function<bool()> connected)
        : logger_(node.get_logger()), link_(link), connected_(std::move(connected))
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        key_dir_ = node.declare_parameter<std::string>("fleet_key_dir", "", descriptor);
        reload_ = node.create_service<Edit>("~/reload_fleet_key",
            [this](Header header, const std::shared_ptr<Edit::Request> request) {
                reload_key(header, *request);
            });
        peers_ = node.create_service<Trigger>("~/get_peer_state",
            [this](Header header, const std::shared_ptr<Trigger::Request>) {
                read_peers(header);
            });
        list_ = node.create_service<Trigger>("~/get_transport_peers",
            [this](Header header, const std::shared_ptr<Trigger::Request>) {
                read_page(header, {});
            });
        edit_ = node.create_service<Edit>("~/edit_transport_peers",
            [this](Header header, const std::shared_ptr<Edit::Request> request) {
                edit(header, *request);
            });
    }

    void disconnected() { complete(disconnected_status); }

private:
    using Trigger = std_srvs::srv::Trigger;
    using Edit = rcl_interfaces::srv::SetParametersAtomically;
    using Header = std::shared_ptr<rmw_request_id_t>;
    static constexpr unsigned disconnected_status = UINT32_MAX;

    struct Listing {
        uint32_t revision = 0, total = 0;
        std::vector<std::string> peers;
    };

    static std::string reason(unsigned status)
    {
        if (status == 2) return "Connected transport does not support peer editing";
        if (status == 3) return "Transport rejected the peer request";
        if (status == 12) return "Transport peer operation busy or list changed";
        if (status == disconnected_status) return "Transport disconnected; edit outcome may be unknown";
        return "Transport peer request failed (status " + std::to_string(status) + ")";
    }

    template<class Service>
    void respond(rclcpp::Service<Service> &service, const Header &header,
                 typename Service::Response response)
    {
        try { service.send_response(*header, response); }
        catch (const std::exception &error) {
            RCLCPP_ERROR(logger_, "Cannot send transport response: %s", error.what());
        }
    }

    void request(uint32_t operation, Bytes bytes, Link::Completion reply,
                 uint32_t property = bridge::transport_peers_property)
    {
        if (!connected_()) { reply(disconnected_status, {}); return; }
        if (reply_ || link_.full()) { reply(12, {}); return; }
        reply_ = std::move(reply);
        link_.command(operation, property, std::move(bytes),
                      [this](unsigned status, bridge::ByteView value) { complete(status, value); },
                      {}, milliseconds() + 2000);
    }

    void complete(unsigned status, bridge::ByteView value = {})
    {
        if (auto reply = std::exchange(reply_, {})) reply(status, value);
    }

    void key_result(const Header &header, bool success, const std::string &message)
    {
        Edit::Response response;
        response.result.successful = success;
        response.result.reason = message;
        respond(*reload_, header, std::move(response));
    }

    static std::string key_error(unsigned status)
    {
        if (status == 2) return "Transport does not support temporary keys";
        if (status == 12) return "Transport busy, pause traffic and retry";
        if (status == disconnected_status) return "Transport disconnected, key state unknown";
        return "Temporary key update failed";
    }

    std::filesystem::path key_path(const Edit::Request &request) const
    {
        if (request.parameters.size() != 1) return {};
        const auto &field = request.parameters.front();
        if (field.name != "path" || field.value.type != rcl_interfaces::msg::ParameterType::PARAMETER_STRING)
            return {};
        const std::filesystem::path path(field.value.string_value);
        const auto name = path.filename();
        if (name.empty() || name == "." || name == ".." || path.native().find('\0') != std::string::npos)
            return {};
        const auto local = key_dir_ / name;
        if (path != name && path != local) return {};
        return local;
    }

    void reload_key(const Header &header, const Edit::Request &input)
    {
        if (key_dir_.empty()) return key_result(header, false, "Set fleet_key_dir at startup");
        auto path = key_path(input);
        if (path.empty()) return key_result(header, false, "Expected one string path inside fleet_key_dir");
        request(2, {}, [this, header, path](unsigned status, bridge::ByteView mode) {
            if (status || mode.size() != 1 || mode[0] > 1)
                return key_result(header, false, key_error(status));
            send_key(header, path);
        }, bridge::fleet_key_property);
    }

    void send_key(const Header &header, const std::filesystem::path &path)
    {
        Bytes key(bridge::fleet_key_size);
        int fd = open(path.c_str(), O_NOFOLLOW | O_RDONLY | O_CLOEXEC | O_NONBLOCK);
        struct stat info{};
        const bool valid = fd >= 0 && !fstat(fd, &info) && S_ISREG(info.st_mode) &&
            info.st_size == off_t(key.size()) && read(fd, key.data(), key.size()) == ssize_t(key.size());
        if (fd >= 0) close(fd);
        if (!valid) return key_result(header, false, "Expected a readable 32-byte fleet key file");
        request(3, std::move(key), [this, header](unsigned status, bridge::ByteView) {
            key_result(header, !status, status ? key_error(status) : "Temporary key active until ESP32 reset");
        }, bridge::fleet_key_property);
    }

    static std::string peer_json(bridge::ByteView value)
    {
        static constexpr const char *labels[] = {"unknown", "matched", "mismatched"};
        auto peers = nlohmann::json::array();
        bridge::Reader reader(value);
        while (reader.remaining()) {
            const auto mac = mac_text(reader.take_view(6));
            const auto rssi = int8_t(reader.number(1));
            const auto verdict = reader.number(1);
            if (verdict >= std::size(labels)) throw std::out_of_range("Invalid peer key status");
            const auto age = reader.number(4);
            peers.push_back({{"mac", mac}, {"rssi", rssi}, {"key_status", labels[verdict]},
                             {"last_seen_ms_ago", age}, {"ack_timeouts", reader.number(4)}});
        }
        return nlohmann::json{{"peers", std::move(peers)}}.dump();
    }

    void read_peers(const Header &header)
    {
        request(2, {}, [this, header](unsigned status, bridge::ByteView value) {
            Trigger::Response response;
            if (status == 2) response.message = "Transport does not support peer diagnostics";
            else if (status) response.message = "Peer state unavailable (status " + std::to_string(status) + ")";
            else {
                try {
                    response.message = peer_json(value);
                    response.success = true;
                } catch (const std::out_of_range &) {
                    response.message = "Invalid peer state response";
                }
            }
            respond(*peers_, header, std::move(response));
        }, bridge::peer_state_property);
    }

    static std::string endpoint_text(bridge::Reader &reader)
    {
        const auto address = reader.take_view(4);
        char text[INET_ADDRSTRLEN];
        if (!inet_ntop(AF_INET, address.data(), text, sizeof(text)))
            throw std::runtime_error("Invalid peer address");
        return std::string(text) + ':' + std::to_string(reader.number(2, true));
    }

    static bool append_page(Listing &listing, bridge::ByteView value)
    {
        bridge::Reader reader(value);
        auto revision = reader.number(4);
        auto total = reader.number(4);
        if (!listing.peers.empty() && (revision != listing.revision || total != listing.total))
            throw std::out_of_range("Peer list changed");
        listing.revision = revision;
        listing.total = total;
        auto count = std::min<std::size_t>(total - listing.peers.size(), bridge::transport_peer_page_size);
        if (reader.remaining() != count * bridge::ipv4_endpoint_size)
            throw std::out_of_range("Invalid endpoint page length");
        for (std::size_t index = 0; index < count; ++index)
            listing.peers.push_back(endpoint_text(reader));
        return listing.peers.size() == listing.total;
    }

    void read_page(const Header &header, Listing listing)
    {
        Bytes query;
        if (!listing.peers.empty()) {
            bridge::number(query, listing.revision, 4);
            bridge::number(query, listing.peers.size(), 4);
        }
        request(2, std::move(query), [this, header, page = std::move(listing)](
                unsigned status, bridge::ByteView value) mutable {
            Trigger::Response response;
            try {
                if (status) response.message = reason(status);
                else if (!append_page(page, value)) return read_page(header, std::move(page));
                else {
                    response.message = nlohmann::json{{"peers", std::move(page.peers)}}.dump();
                    response.success = true;
                }
            } catch (const std::exception &error) {
                response.message = error.what();
            }
            respond(*list_, header, std::move(response));
        });
    }

    static std::optional<Bytes> edit_field(const Edit::Request &request)
    {
        if (request.parameters.size() != 1) return std::nullopt;
        const auto &parameter = request.parameters.front();
        const auto operation = parameter.name == "add" ? 1 : parameter.name == "remove" ? 2 : 0;
        if (!operation || parameter.value.type != rcl_interfaces::msg::ParameterType::PARAMETER_STRING)
            return std::nullopt;
        return endpoint_field(operation, parameter.value.string_value);
    }

    static std::optional<Bytes> endpoint_field(uint8_t operation, const std::string &text)
    {
        const auto split = text.find(':');
        if (split == std::string::npos) return std::nullopt;
        unsigned port = 0;
        auto result = std::from_chars(text.data() + split + 1, text.data() + text.size(), port);
        if (result.ec != std::errc{} || result.ptr != text.data() + text.size() || !port || port > 65535)
            return std::nullopt;
        Bytes bytes(5);
        bytes[0] = operation;
        if (inet_pton(AF_INET, text.substr(0, split).c_str(), bytes.data() + 1) != 1) return std::nullopt;
        bridge::number(bytes, port, 2, true);
        return bytes;
    }

    void edit(const Header &header, const Edit::Request &edit)
    {
        auto bytes = edit_field(edit);
        if (!bytes) {
            Edit::Response response;
            response.result.reason = "Send one string parameter named add or remove with an IPv4:port value";
            respond(*edit_, header, std::move(response));
            return;
        }
        request(3, std::move(*bytes), [this, header](unsigned status, bridge::ByteView) {
            Edit::Response response;
            response.result.successful = !status;
            if (status) response.result.reason = reason(status);
            respond(*edit_, header, std::move(response));
        });
    }

    rclcpp::Logger logger_;
    Link &link_;
    std::function<bool()> connected_;
    std::filesystem::path key_dir_;
    rclcpp::Service<Trigger>::SharedPtr list_, peers_;
    rclcpp::Service<Edit>::SharedPtr edit_, reload_;
    Link::Completion reply_;
};
}  // namespace host
