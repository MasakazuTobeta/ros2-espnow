#pragma once

#include "link.hpp"
#include <arpa/inet.h>
#include <charconv>
#include <optional>
#include <utility>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace host {

class TransportPeers {
public:
    TransportPeers(rclcpp::Node &node, Link &link, std::function<bool()> connected)
        : logger_(node.get_logger()), link_(link), connected_(std::move(connected))
    {
        list_ = node.create_service<List>("~/get_transport_peers",
            [this](Header header, const std::shared_ptr<List::Request>) {
                read_page(header, std::make_shared<Listing>());
            });
        edit_ = node.create_service<Edit>("~/edit_transport_peers",
            [this](Header header, const std::shared_ptr<Edit::Request> request) {
                edit(header, *request);
            });
    }

    void received(bridge::ByteView value)
    {
        if (reply_) value_.assign(value.begin(), value.end());
    }

    void disconnected() { complete(disconnected_status); }

private:
    using List = std_srvs::srv::Trigger;
    using Edit = rcl_interfaces::srv::SetParametersAtomically;
    using Header = std::shared_ptr<rmw_request_id_t>;
    using Reply = std::function<void(unsigned, bridge::ByteView)>;
    static constexpr unsigned disconnected_status = UINT32_MAX;

    struct Listing {
        uint32_t revision = 0, total = 0, offset = 0;
        std::string json = "{\"peers\":[";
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
            RCLCPP_ERROR(logger_, "Cannot send transport peer response: %s", error.what());
        }
    }

    void request(uint32_t operation, Bytes bytes, Reply reply)
    {
        if (!connected_()) { reply(disconnected_status, {}); return; }
        if (reply_ || link_.full()) { reply(12, {}); return; }
        value_.clear();
        reply_ = std::move(reply);
        link_.command(operation, bridge::transport_peers_property, std::move(bytes),
                      [this](unsigned status) { complete(status); }, {}, milliseconds() + 2000);
    }

    void complete(unsigned status)
    {
        if (!reply_) return;
        auto reply = std::exchange(reply_, {});
        auto value = std::move(value_);
        reply(status, bridge::bytes_view(value));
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
        if (listing.offset && (revision != listing.revision || total != listing.total))
            throw std::out_of_range("Peer list changed");
        listing.revision = revision;
        listing.total = total;
        auto count = std::min<std::size_t>(total - listing.offset, bridge::transport_peer_page_size);
        if (reader.remaining() != count * bridge::ipv4_endpoint_size)
            throw std::out_of_range("Invalid endpoint page length");
        for (std::size_t index = 0; index < count; ++index) {
            if (listing.offset) listing.json += ',';
            listing.json += '"' + endpoint_text(reader) + '"';
            ++listing.offset;
        }
        return listing.offset == listing.total;
    }

    void read_page(const Header &header, const std::shared_ptr<Listing> &listing)
    {
        Bytes query;
        if (listing->offset) {
            bridge::number(query, listing->revision, 4);
            bridge::number(query, listing->offset, 4);
        }
        request(2, std::move(query), [this, header, listing](unsigned status, bridge::ByteView value) {
            list_reply(header, listing, status, value);
        });
    }

    void list_reply(const Header &header, const std::shared_ptr<Listing> &listing,
                    unsigned status, bridge::ByteView value)
    {
        List::Response response;
        if (status) response.message = reason(status);
        else {
            try {
                if (!append_page(*listing, value)) { read_page(header, listing); return; }
                response.success = true;
                response.message = listing->json + "]}";
            } catch (const std::exception &error) {
                response.message = error.what();
            }
        }
        respond(*list_, header, std::move(response));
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
    rclcpp::Service<List>::SharedPtr list_;
    rclcpp::Service<Edit>::SharedPtr edit_;
    Reply reply_;
    Bytes value_;
};
}  // namespace host
