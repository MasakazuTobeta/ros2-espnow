#pragma once

#include "spinel.hpp"
#include <algorithm>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <iomanip>
#include <string>
#include <deque>
#include <array>

namespace bridge {
constexpr uint32_t info_property = 2000000;
constexpr uint32_t peers_property = 2000001;
constexpr uint32_t advertise_property = 2000002;
constexpr uint32_t stats_property = 2000003;
constexpr uint32_t stream_property = 2000004;
constexpr uint32_t timeout_property = 2000005;
inline const Bytes broadcast(6, 255);
constexpr std::size_t duplicate_capacity = 128;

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

inline bool request_code(uint16_t code)
{
    return code == 0x301 || code == 0x401 || code == 0x403 || code == 0x405;
}
inline bool response_code(uint16_t code)
{
    return code == 0x302 || code == 0x402 || code == 0x404 || code == 0x406;
}
inline Bytes exchange_key(const Bytes &mac, const Bytes &id, bool response)
{
    Bytes key = mac;
    key.insert(key.end(), id.begin(), id.end());
    key.push_back(response);
    return key;
}

// Platform adapters provide nonblocking, bounded output queues and a monotonic clock.
class NetworkCore {
public:
    using Radio = std::function<bool(const Bytes &, const Bytes &)>;
    using Serial = std::function<bool(const Bytes &)>;
    NetworkCore(Bytes mac, Radio radio, Serial serial, bool async_radio = false, uint16_t capacity = 20)
        : mac_(std::move(mac)), radio_(std::move(radio)), serial_(std::move(serial)),
          async_radio_(async_radio), peer_capacity_(capacity)
    {
        if (mac_.size() != 6) throw std::invalid_argument("MAC length");
    }

    std::function<bool(uint8_t)> set_channel = [](uint8_t) { return true; };
    std::function<bool(const Bytes &, bool)> change_peer = [](const Bytes &, bool) { return true; };
    void radio_complete(bool success)
    {
        if (!radio_inflight_) return;
        radio_inflight_ = false;
        finish_radio(radio_header_, success);
    }
    void receive_drops(uint32_t count) { rx_drops_ += count; }
    void usb(const Bytes &data)
    {
        uint8_t header = 0x80;
        try {
            Reader reader(data);
            header = reader.number(1);
            if ((header & 0xf0) != 0x80 || !(header & 15)) return;
            auto command = unpack(reader);
            auto property = unpack(reader);
            dispatch(header, command, property, reader.take(reader.remaining()));
        } catch (const std::out_of_range &) {
            status(header, 3);
        }
    }

    void receive(const Bytes &source, const Bytes &wire, int8_t rssi = -40)
    {
        try {
            if (wire.size() > 1470) return;
            auto frame = parse_radio(wire);
            if (frame.source != source || frame.scope != scope_) return;
            ++rx_count_;
            rssi_ = rssi;
            if (frame.function == 0x501 || frame.function == 0x502) {
                acknowledge(source, frame);
            } else if (request_code(frame.function) || response_code(frame.function)) {
                reliable_receive(source, wire, frame);
            } else {
                forward(source, wire, frame.function == 0x101);
            }
        } catch (const std::out_of_range &) {
            ++rx_drops_;
        }
    }

    void update_time(uint64_t now)
    {
        now_ = now;
        expire_duplicates();
    }
    uint64_t next_deadline() const
    {
        if (!radio_inflight_ && queue_size()) return now_;
        uint64_t due = enabled_ ? next_advertisement_ : UINT64_MAX;
        for (const auto &entry : pending_) due = std::min(due, entry.second.due);
        for (const auto &entry : duplicates_) due = std::min(due, entry.second);
        for (const auto &queue : transmissions_)
            for (const auto &entry : queue) due = std::min(due, entry.expires);
        return due;
    }
    void tick(uint64_t now)
    {
        update_time(now);
        expire_queued();
        if (enabled_ && now >= next_advertisement_) {
            next_advertisement_ = now + 1000;
            advertise();
        }
        retry();
        drain();
    }

private:
    struct Pending { Bytes mac, wire, id; bool response; uint64_t due; unsigned attempts; };
    void reply(uint8_t header, uint32_t command, uint32_t property, const Bytes &value)
    {
        Bytes message{header};
        packed(message, command);
        packed(message, property);
        message.insert(message.end(), value.begin(), value.end());
        serial_(message);
    }
    void status(uint8_t header, uint32_t status_code)
    {
        Bytes value;
        packed(value, status_code);
        reply(header, 6, 0, value);
    }
    void dispatch(uint8_t header, uint32_t command, uint32_t property, const Bytes &value)
    {
        if (command == 2) { get(header, property, value); return; }
        if (property == peers_property) { peer_edit(header, command, value); return; }
        if (command != 3) { status(header, 2); return; }
        if (property == advertise_property) { configure(header, value); return; }
        if (property == stream_property) { transmit(header, value); return; }
        status(header, 2);
    }
    void get(uint8_t header, uint32_t property, const Bytes &request)
    {
        if (!request.empty()) { status(header, 3); return; }
        Bytes value;
        if (property == info_property) {
            number(value, 1, 2);
            value.insert(value.end(), mac_.begin(), mac_.end());
            number(value, 1470, 2);
            number(value, peer_capacity_, 2);
        } else if (property == peers_property) {
            for (const auto &peer : peers_) value.insert(value.end(), peer.begin(), peer.end());
        } else if (property == advertise_property) {
            value = configuration_;
        } else if (property == stats_property) {
            value.push_back(channel_);
            number(value, queue_size(), 2);
            number(value, 0, 2);
            for (auto count : {tx_ok_, tx_failed_, rx_count_, tx_drops_, rx_drops_})
                number(value, count, 4);
        } else { status(header, 2); return; }
        reply(header, 6, property, value);
    }
    void peer_edit(uint8_t header, uint32_t command, const Bytes &value)
    {
        if (command == 3 && value.empty()) {
            purge_peers(header);
            return;
        }
        if (value.size() != 6) { status(header, 3); return; }
        if (command == 4) {
            if (peers_.size() >= peer_capacity_ && !peers_.count(value)) { status(header, 11); return; }
            if (!edit_peer(value, true)) { status(header, 1); return; }
        } else if (command == 5) {
            if (!edit_peer(value, false)) { status(header, 1); return; }
        } else { status(header, 2); return; }
        reply(header, command + 3, peers_property, value);
    }
    bool edit_peer(const Bytes &mac, bool insert)
    {
        if (!change_peer(mac, insert)) return false;
        if (insert) peers_.insert(mac); else peers_.erase(mac);
        return true;
    }
    void purge_peers(uint8_t header)
    {
        while (!peers_.empty()) {
            auto mac = *peers_.begin();
            if (!edit_peer(mac, false)) { status(header, 1); return; }
        }
        reply(header, 6, peers_property, {});
    }
    void configure(uint8_t header, const Bytes &value)
    {
        if (value.size() < 4 || (value.size() - 4) % 9) { status(header, 3); return; }
        Reader reader(value);
        auto enabled = reader.number(1);
        auto channel = reader.number(1);
        auto scope = reader.number(2);
        if (enabled > 1 || channel < 1 || channel > 11) { status(header, 3); return; }
        for (std::size_t i = 4; i < value.size(); i += 9)
            if (value[i] > 2) { status(header, 3); return; }
        if (!set_channel(channel)) { status(header, 1); return; }
        configuration_ = value;
        enabled_ = enabled;
        if (!enabled_) transmissions_[0].clear();
        channel_ = channel;
        scope_ = scope;
        cursor_ = 0;
        next_advertisement_ = now_;
        reply(header, 6, advertise_property, value);
    }
    struct Transmission { Bytes mac, wire; uint8_t header; uint64_t expires; };
    void cancel_retries(const Transmission &entry)
    {
        for (auto it = pending_.begin(); it != pending_.end();) {
            if (it->second.mac == entry.mac && it->second.wire == entry.wire)
                it = pending_.erase(it);
            else ++it;
        }
        for (auto &queue : transmissions_)
            queue.erase(std::remove_if(queue.begin(), queue.end(), [&](const auto &queued) {
                return !queued.header && queued.mac == entry.mac && queued.wire == entry.wire;
            }), queue.end());
    }
    void expire_queued()
    {
        for (auto &queue : transmissions_) {
            auto found = std::find_if(queue.begin(), queue.end(), [&](const auto &entry) {
                return entry.header && entry.expires <= now_;
            });
            if (found == queue.end()) continue;
            auto expired = std::move(*found);
            queue.erase(found);
            cancel_retries(expired);
            ++tx_drops_;
            status(expired.header, 12);
        }
    }
    std::size_t queue_size() const
    {
        std::size_t count = 0;
        for (const auto &queue : transmissions_) count += queue.size();
        return count;
    }
    unsigned priority(const Bytes &wire)
    {
        auto code = uint16_t(wire.at(2)) << 8 | wire.at(3);
        if (code == 0x101) return 0;
        if (code == 0x501 || code == 0x502) return 1;
        if (request_code(code) || response_code(code)) return 2;
        return 3;
    }
    bool send(const Bytes &mac, const Bytes &wire, uint8_t header = 0)
    {
        auto group = priority(wire);
        if (queue_size() >= 50) { ++tx_drops_; return false; }
        transmissions_[group].push_back({mac, wire, header, header ? now_ + 500 : UINT64_MAX});
        return true;
    }
    void finish_radio(uint8_t header, bool success)
    {
        if (success) ++tx_ok_; else ++tx_failed_;
        if (header) status(header, success ? 0 : 1);
    }
    void drain()
    {
        if (radio_inflight_) return;
        auto group = next_group();
        if (group == 4) return;
        auto entry = std::move(transmissions_[group].front());
        transmissions_[group].pop_front();
        radio_inflight_ = async_radio_;
        radio_header_ = entry.header;
        bool success = radio_(entry.mac, entry.wire);
        if (!async_radio_ || !success) {
            radio_inflight_ = false;
            finish_radio(entry.header, success);
        }
    }
    unsigned next_group()
    {
        if (!transmissions_[0].empty()) return 0;
        if (!transmissions_[1].empty()) return 1;
        if (!transmissions_[2].empty() && (burst_ < 4 || transmissions_[3].empty())) {
            ++burst_;
            return 2;
        }
        if (!transmissions_[3].empty()) { burst_ = 0; return 3; }
        return 4;
    }
    void transmit(uint8_t header, const Bytes &value)
    {
        Reader reader(value);
        auto mac = reader.take(6);
        auto length = reader.number(2);
        auto wire = reader.take(length);
        if (reader.remaining() || wire.size() > 1470) { status(header, 3); return; }
        auto frame = parse_radio(wire);
        if (frame.source != mac_ || frame.scope != scope_) { status(header, 3); return; }
        if (mac != broadcast && !peers_.count(mac)) { status(header, 13); return; }
        submit(header, mac, wire, frame);
    }
    void submit(uint8_t header, const Bytes &mac, const Bytes &wire, const RadioFrame &frame)
    {
        if (request_code(frame.function) || response_code(frame.function)) {
            if (frame.payload.size() < 8) { status(header, 3); return; }
            if (pending_.size() >= 50) { status(header, 12); return; }
        }
        if (!send(mac, wire, header)) { status(header, 12); return; }
        if (request_code(frame.function) || response_code(frame.function)) track(mac, wire, frame);
    }
    void track(const Bytes &mac, const Bytes &wire, const RadioFrame &frame)
    {
        Bytes id(frame.payload.begin(), frame.payload.begin() + 8);
        bool response = response_code(frame.function);
        pending_[exchange_key(mac, id, response)] = {mac, wire, id, response, now_ + 100, 1};
    }
    bool forward(const Bytes &source, const Bytes &wire, bool advertisement)
    {
        Bytes value = source;
        const auto &destination = advertisement ? broadcast : mac_;
        value.insert(value.end(), destination.begin(), destination.end());
        value.push_back(uint8_t(rssi_));
        number(value, wire.size(), 2);
        value.insert(value.end(), wire.begin(), wire.end());
        bool accepted = serial_message(stream_property, value);
        if (!accepted) ++rx_drops_;
        return accepted;
    }
    bool serial_message(uint32_t property, const Bytes &value)
    {
        Bytes message{0x80};
        packed(message, 6);
        packed(message, property);
        message.insert(message.end(), value.begin(), value.end());
        return serial_(message);
    }
    void acknowledge(const Bytes &source, const RadioFrame &frame)
    {
        if (frame.payload.size() != 8) return;
        pending_.erase(exchange_key(source, frame.payload, frame.function == 0x502));
    }
    void reliable_receive(const Bytes &source, const Bytes &wire, const RadioFrame &frame)
    {
        if (frame.payload.size() < 8) return;
        Bytes id(frame.payload.begin(), frame.payload.begin() + 8);
        bool response = response_code(frame.function);
        auto key = exchange_key(source, id, response);
        if (!duplicates_.count(key)) {
            if (duplicates_.size() * 5 > duplicate_capacity * 4 || !forward(source, wire, false)) return;
            duplicates_[key] = now_ + 2000;
        }
        send(source, radio_frame(scope_, response ? 0x502 : 0x501, mac_, id));
    }
    void expire_duplicates()
    {
        for (auto it = duplicates_.begin(); it != duplicates_.end();) {
            if (it->second <= now_) it = duplicates_.erase(it); else ++it;
        }
    }
    void retry()
    {
        for (auto it = pending_.begin(); it != pending_.end();) {
            auto &entry = it->second;
            if (entry.due > now_) { ++it; continue; }
            if (entry.attempts >= 4) {
                Bytes event = entry.mac;
                event.insert(event.end(), entry.id.begin(), entry.id.end());
                event.push_back(entry.response);
                serial_message(timeout_property, event);
                it = pending_.erase(it);
            } else {
                send(entry.mac, entry.wire);
                entry.due = now_ + 100;
                ++entry.attempts;
                ++it;
            }
        }
    }
    std::string descriptor(std::size_t index)
    {
        Reader reader(configuration_);
        reader.take(index + 1);
        auto name = reader.number(4);
        auto type = reader.number(4);
        std::ostringstream out;
        out << "{\"name_hash\":\"" << std::hex << std::setfill('0') << std::setw(8)
            << name << "\",\"type_hash\":\"" << std::setw(8) << type << "\"}";
        return out.str();
    }
    void advertise()
    {
        const std::size_t count = (configuration_.size() - 4) / 9;
        std::vector<std::string> groups(3);
        for (std::size_t n = 0; n < std::min(count, std::size_t(29)); ++n) {
            auto index = 4 + cursor_ * 9;
            auto &group = groups[configuration_[index]];
            if (!group.empty()) group += ",";
            group += descriptor(index);
            cursor_ = (cursor_ + 1) % count;
        }
        std::string json = "{\"topics\":[" + groups[0] + "],\"services\":[" +
                           groups[1] + "],\"actions\":[" + groups[2] + "]}";
        send(broadcast, radio_frame(scope_, 0x101, mac_, Bytes(json.begin(), json.end())));
    }

    std::array<std::deque<Transmission>, 4> transmissions_;
    unsigned burst_ = 0;
    Bytes mac_;
    Radio radio_;
    Serial serial_;
    std::set<Bytes> peers_;
    bool async_radio_ = false, radio_inflight_ = false;
    uint8_t radio_header_ = 0;
    uint16_t peer_capacity_ = 20;
    int8_t rssi_ = -40;
    Bytes configuration_{0, 1, 0, 0};
    bool enabled_ = false;
    uint8_t channel_ = 1;
    uint16_t scope_ = 0;
    uint64_t now_ = 0, next_advertisement_ = 0;
    std::size_t cursor_ = 0;
    std::map<Bytes, Pending> pending_;
    std::map<Bytes, uint64_t> duplicates_;
    uint32_t tx_ok_ = 0, tx_failed_ = 0, rx_count_ = 0, tx_drops_ = 0, rx_drops_ = 0;
};
}
