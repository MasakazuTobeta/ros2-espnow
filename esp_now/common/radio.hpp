#pragma once
#include "spinel.hpp"
#include <algorithm>
#include <array>
#include <set>

namespace bridge {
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

constexpr uint16_t advertisement_code = 0x101;
constexpr uint16_t topic_code = 0x201;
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
constexpr uint16_t request_ack = 0x501;
constexpr uint16_t response_ack = 0x502;

struct RadioFrame {
    uint16_t scope;
    uint16_t function;
    Bytes source;
    Bytes payload;
};

inline Bytes radio_frame(uint16_t scope, uint16_t function, const Bytes &mac, const Bytes &payload)
{
    Bytes out;
    number(out, scope, 2, true);
    number(out, function, 2, true);
    out.insert(out.end(), mac.begin(), mac.end());
    number(out, payload.size(), 2, true);
    out.insert(out.end(), payload.begin(), payload.end());
    number(out, crc(out), 2, true);
    return out;
}

inline RadioFrame parse_radio(const Bytes &wire)
{
    Reader reader(wire);
    RadioFrame frame{uint16_t(reader.number(2, true)), uint16_t(reader.number(2, true)),
                     reader.take(6), {}};
    auto size = reader.number(2, true);
    frame.payload = reader.take(size);
    if (reader.remaining() != 2) throw std::out_of_range("Radio length");
    auto checksum = reader.number(2, true);
    if (checksum != crc(Bytes(wire.begin(), wire.end() - 2)))
        throw std::out_of_range("Radio CRC");
    return frame;
}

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
inline bool ack_code(uint16_t code)
{
    return code == request_ack || code == response_ack;
}
inline Bytes exchange_key(const Bytes &mac, const Bytes &id, bool response)
{
    Bytes key = mac;
    key.insert(key.end(), id.begin(), id.end());
    key.push_back(response);
    return key;
}

}
