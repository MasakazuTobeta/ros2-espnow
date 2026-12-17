#pragma once
#include "spinel.hpp"
#include <algorithm>
#include <array>
#include <set>

namespace bridge {
// C++17 equivalent of std::erase_if for associative containers.
template<class Map, class Predicate>
void erase_entries(Map &entries, Predicate remove)
{
    for (auto it = entries.begin(); it != entries.end();)
        if (remove(*it)) it = entries.erase(it); else ++it;
}

constexpr uint32_t info_property = 2000000;
constexpr uint32_t peers_property = 2000001;
constexpr uint32_t advertise_property = 2000002;
constexpr uint32_t stats_property = 2000003;
constexpr uint32_t stream_property = 2000004;
constexpr uint32_t timeout_property = 2000005;
constexpr uint32_t routed_property = 2000006;
constexpr uint32_t discovery_property = 2000007;
constexpr uint32_t selected_property = 2000008;
constexpr uint32_t routes_property = 2000009;
constexpr uint32_t expired_property = 2000010;
constexpr uint32_t rate_property = 2000012;
constexpr uint32_t transport_peers_property = 2000013;
constexpr uint32_t fleet_key_property = 2000014;
constexpr uint32_t peer_state_property = 2000015;
constexpr std::size_t fleet_key_size = 32;
constexpr std::size_t ipv4_endpoint_size = 6, transport_peer_page_size = 128;
inline constexpr std::array<uint32_t, 11> phy_rates_kbps{
    250, 500, 1000, 2000, 5500, 6000, 9000, 11000, 12000, 18000, 24000};
inline bool valid_phy_rate(uint64_t rate)
{
    return std::find(phy_rates_kbps.begin(), phy_rates_kbps.end(), rate) != phy_rates_kbps.end();
}
inline const Bytes broadcast(6, 255);
template<class Apply>
bool change_phy_rate(const std::set<Bytes> &peers, uint32_t previous, uint32_t next, Apply apply)
{
    auto destinations = peers;
    destinations.insert(broadcast);
    for (const auto &mac : destinations) {
        if (apply(mac, next)) continue;
        for (const auto &rollback : destinations)
            if (!apply(rollback, previous)) throw std::runtime_error("Cannot restore PHY rate");
        return false;
    }
    return true;
}
constexpr std::size_t duplicate_capacity = 128;
constexpr std::size_t radio_frame_limit = 1470;
constexpr uint16_t native_peer_capacity = 17;

constexpr uint16_t advertisement_code = 0x101;
constexpr uint16_t topic_code = 0x201;
constexpr uint8_t routed_encoding_version = 4;
constexpr uint16_t acknowledged_topic_code = 0x202;
constexpr uint8_t default_topic_retry_ms = 10;
constexpr uint16_t service_request = 0x301;
constexpr uint16_t service_response = 0x302;
constexpr uint16_t send_goal_request = 0x401;
constexpr uint16_t send_goal_response = 0x402;
constexpr uint16_t cancel_goal_request = 0x403;
constexpr uint16_t cancel_goal_response = 0x404;
constexpr uint16_t get_result_request = 0x405;
constexpr uint16_t get_result_response = 0x406;
constexpr uint16_t feedback_code = 0x410;
constexpr uint16_t status_code = 0x411;
constexpr uint16_t acknowledged_feedback_code = 0x412;
constexpr uint16_t request_ack = 0x501;
constexpr uint16_t response_ack = 0x502;
constexpr uint16_t topic_ack = 0x503;

struct RadioFrame {
    uint16_t scope;
    uint16_t function;
    Bytes source;
    ByteView payload;
};

constexpr std::size_t radio_envelope_size = 14;

// Payload views must remain valid while the output buffer grows.
inline void append_radio_frame(Bytes &out, uint16_t scope, uint16_t function,
                               const Bytes &mac, ByteView prefix, ByteView body)
{
    const auto offset = out.size();
    const auto payload_size = prefix.size() + body.size();
    out.reserve(offset + radio_envelope_size + payload_size);
    number(out, scope, 2, true);
    number(out, function, 2, true);
    out.insert(out.end(), mac.begin(), mac.end());
    number(out, payload_size, 2, true);
    out.insert(out.end(), prefix.begin(), prefix.end());
    out.insert(out.end(), body.begin(), body.end());
    number(out, crc(bytes_view(out).substr(offset)), 2, true);
}

inline Bytes radio_frame(uint16_t scope, uint16_t function, const Bytes &mac, const Bytes &payload)
{
    Bytes out;
    append_radio_frame(out, scope, function, mac, {}, bytes_view(payload));
    return out;
}

// The payload view lives as long as the wire's storage.
inline RadioFrame parse_radio(ByteView wire)
{
    Reader reader(wire);
    RadioFrame frame{uint16_t(reader.number(2, true)), uint16_t(reader.number(2, true)),
                     reader.take(6), {}};
    auto size = reader.number(2, true);
    frame.payload = reader.take_view(size);
    if (reader.remaining() != 2) throw std::out_of_range("Radio length");
    auto checksum = reader.number(2, true);
    if (checksum != crc(wire.substr(0, wire.size() - 2)))
        throw std::out_of_range("Radio CRC");
    return frame;
}

inline RadioFrame parse_radio(const Bytes &wire)
{
    return parse_radio(bytes_view(wire));
}
RadioFrame parse_radio(Bytes &&wire) = delete;

inline bool initial_request(uint16_t code)
{
    return code == service_request || code == send_goal_request;
}
inline bool request_code(uint16_t code)
{
    return initial_request(code) || code == cancel_goal_request || code == get_result_request;
}
inline bool response_code(uint16_t code)
{
    return code == service_response || code == send_goal_response || code == cancel_goal_response || code == get_result_response;
}
inline bool is_exchange(uint16_t code)
{
    return request_code(code) || response_code(code);
}
inline bool ack_code(uint16_t code)
{
    return code == request_ack || code == response_ack || code == topic_ack;
}
inline bool acknowledged_sample(uint16_t code)
{
    return code == acknowledged_topic_code || code == acknowledged_feedback_code;
}
enum class Delivery : uint8_t { unicast, broadcast };

inline bool unicast_mac(const Bytes &mac)
{
    return mac.size() == 6 && !(mac.front() & 1);
}

inline bool valid_delivery(uint16_t code, Delivery delivery)
{
    if (delivery == Delivery::broadcast) return code == advertisement_code;
    return code == topic_code || acknowledged_sample(code) || is_exchange(code) ||
           code == feedback_code || code == status_code || ack_code(code);
}

inline bool topic_data_code(uint16_t code)
{
    return code == topic_code || code == acknowledged_topic_code;
}

}
