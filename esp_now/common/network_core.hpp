#pragma once

#include "radio.hpp"
#include "discovery.hpp"
#include <algorithm>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <iomanip>
#include <string>
#include <deque>
#include <array>
#include <optional>

namespace bridge {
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
    std::function<bool(uint32_t, const std::set<Bytes> &)> set_rate =
        [](uint32_t, const std::set<Bytes> &) { return true; };
    void radio_complete(bool success)
    {
        if (!radio_inflight_) return;
        radio_inflight_ = false;
        finish_radio(radio_header_, success);
        auto batch = radio_fanout_;
        radio_fanout_ = nullptr;
        finish_fanout(batch, success ? 0 : 1);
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
            dispatch_radio(source, wire, frame);
        } catch (const std::out_of_range &) {
            ++rx_drops_;
        }
    }

    void update_time(uint64_t now)
    {
        now_ = now;
        expire_duplicates();
        expire_discovery();
    }
    uint64_t next_deadline() const
    {
        if (!radio_inflight_ && queue_size()) return now_;
        uint64_t due = enabled_ ? next_advertisement_ : UINT64_MAX;
        for (const auto &entry : pending_) due = std::min(due, entry.second.due);
        for (const auto &entry : duplicates_) due = std::min(due, entry.second);
        for (const auto &queue : transmissions_)
            for (const auto &entry : queue) due = std::min(due, entry.expires);
        due = std::min(due, discovery_.deadline());
        for (const auto &[mac, peer] : learned_)
            if (!peer_busy(mac)) due = std::min(due, std::max(peer.expires, peer.retry_at));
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
    void dispatch_radio(const Bytes &source, const Bytes &wire, const RadioFrame &frame)
    {
        if (frame.function == advertisement_code) {
            if (learn_advertisement(source, frame.payload)) forward(source, wire, true);
        } else if (ack_code(frame.function)) {
            acknowledge(source, frame);
        } else if (request_code(frame.function) || response_code(frame.function)) {
            if (!learn_peer(source)) { ++rx_drops_; return; }
            reliable_receive(source, wire, frame);
        } else forward(source, wire, false);
    }
    struct Pending { Bytes mac, wire, id; bool response; uint64_t due; unsigned attempts; };
    struct LearnedPeer { uint32_t handle; uint64_t expires; uint64_t retry_at = 0; unsigned failures = 0; };
    bool learn_peer(const Bytes &mac)
    {
        if (mac == mac_ || (mac.front() & 1)) return false;
        if (!peers_.count(mac)) {
            if (peers_.size() >= peer_capacity_ || !edit_peer(mac, true)) return false;
        }
        auto peer = learned_.find(mac);
        if (peer == learned_.end()) {
            if (next_handle_ == UINT32_MAX) return false;
            peer = learned_.emplace(mac, LearnedPeer{++next_handle_, 0}).first;
        }
        peer->second.expires = now_ + lease_ms_;
        peer->second.retry_at = 0;
        peer->second.failures = 0;
        return true;
    }
    bool learn_advertisement(const Bytes &mac, const Bytes &payload)
    {
        auto descriptors = parse_descriptors(payload);
        if (!discovery_.fits(mac, descriptors) || !learn_peer(mac)) { ++rx_drops_; return false; }
        discovery_.merge(mac, descriptors, now_ + lease_ms_);
        return true;
    }
    bool peer_busy(const Bytes &mac) const
    {
        if (radio_inflight_ && radio_destination_ == mac) return true;
        for (const auto &queue : transmissions_)
            for (const auto &entry : queue)
                if (entry.mac == mac) return true;
        for (const auto &entry : pending_)
            if (entry.second.mac == mac) return true;
        return false;
    }
    void expire_discovery()
    {
        discovery_.expire(now_);
        for (auto it = learned_.begin(); it != learned_.end();) {
            if (it->second.expires <= now_ && !peer_busy(it->first) && remove_expired(it->first, it->second))
                it = learned_.erase(it);
            else ++it;
        }
    }
    bool remove_expired(const Bytes &mac, LearnedPeer &peer)
    {
        if (now_ < peer.retry_at) return false;
        if (edit_peer(mac, false)) { notify_expired(mac, peer); return true; }
        peer.retry_at = now_ + 100;
        if (++peer.failures >= 50) throw std::runtime_error("ESP-NOW peer removal stalled");
        return false;
    }
    void notify_expired(const Bytes &mac, const LearnedPeer &peer)
    {
        if (!routed_rx_) return;
        Bytes value;
        number(value, peer.handle, 4);
        value.insert(value.end(), mac.begin(), mac.end());
        if (!serial_message(expired_property, value)) ++rx_drops_;
    }
    bool clear_learned()
    {
        while (!learned_.empty()) {
            auto mac = learned_.begin()->first;
            if (!edit_peer(mac, false)) return false;
            discovery_.forget(mac);
            learned_.erase(mac);
        }
        return true;
    }
    void configure_discovery(uint8_t header, const Bytes &value)
    {
        if (value.size() != 5) { status(header, 3); return; }
        Reader reader(value);
        auto lease = reader.number(4);
        auto routed = reader.number(1);
        if (!lease || routed > 1) { status(header, 3); return; }
        lease_ms_ = lease;
        routed_rx_ = routed;
        reply(header, 6, discovery_property, value);
    }
    void query_routes(uint8_t header, const Bytes &request)
    {
        Reader reader(request);
        Endpoint endpoint{uint8_t(reader.number(1)), uint32_t(reader.number(4, true)),
                          uint32_t(reader.number(4, true))};
        if (reader.remaining() || endpoint.kind > 2) { status(header, 3); return; }
        Bytes value{0};
        for (const auto &[key, expires] : discovery_.entries()) {
            if (!(key.first == endpoint) || expires <= now_) continue;
            ++value[0];
            value.insert(value.end(), key.second.begin(), key.second.end());
            number(value, learned_.at(key.second).handle, 4);
            number(value, expires - now_, 4);
        }
        reply(header, 6, routes_property, value);
    }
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
        set(header, property, value);
    }
    void set(uint8_t header, uint32_t property, const Bytes &value)
    {
        if (property == routes_property) {
            if (!value.empty()) { status(header, 3); return; }
            purge_peers(header, routes_property);
            return;
        }
        if (property == advertise_property) { configure(header, value); return; }
        if (property == stream_property) { transmit(header, value); return; }
        if (property == routed_property) { transmit_routed(header, value); return; }
        if (property == discovery_property) { configure_discovery(header, value); return; }
        if (property == rate_property) { configure_rate(header, value); return; }
        status(header, 2);
    }
    void configure_rate(uint8_t header, const Bytes &value)
    {
        if (value.size() != 4) { status(header, 3); return; }
        Reader reader(value);
        auto rate = uint32_t(reader.number(4));
        if (!valid_phy_rate(rate)) { status(header, 3); return; }
        if (radio_inflight_) { status(header, 12); return; }
        if (!set_rate(rate, peers_)) { status(header, 1); return; }
        phy_rate_ = rate;
        reply(header, 6, rate_property, value);
    }
    void get(uint8_t header, uint32_t property, const Bytes &request)
    {
        if (property == routes_property) { query_routes(header, request); return; }
        if (!request.empty()) { status(header, 3); return; }
        if (property == rate_property) {
            Bytes value;
            number(value, phy_rate_, 4);
            reply(header, 6, property, value);
            return;
        }
        if (property == routed_property) { reply(header, 6, property, {2}); return; }
        if (property == discovery_property) {
            Bytes value;
            number(value, lease_ms_, 4);
            value.push_back(routed_rx_);
            reply(header, 6, property, value);
            return;
        }
        get_standard(header, property, request);
    }
    void get_standard(uint8_t header, uint32_t property, const Bytes &request)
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
            learned_.erase(value);
            discovery_.forget(value);
        } else { status(header, 2); return; }
        reply(header, command + 3, peers_property, value);
    }
    bool edit_peer(const Bytes &mac, bool insert)
    {
        if (!change_peer(mac, insert)) return false;
        if (insert) peers_.insert(mac); else peers_.erase(mac);
        return true;
    }
    void purge_peers(uint8_t header, uint32_t property = peers_property)
    {
        while (!peers_.empty()) {
            auto mac = *peers_.begin();
            if (!edit_peer(mac, false)) { status(header, 1); return; }
            learned_.erase(mac);
            discovery_.forget(mac);
        }
        if (property == peers_property) routed_rx_ = false;
        reply(header, 6, property, {});
    }
    void configure(uint8_t header, const Bytes &value)
    {
        if (!valid_configuration(value)) { status(header, 3); return; }
        Reader reader(value);
        auto enabled = reader.number(1);
        auto channel = reader.number(1);
        auto scope = reader.number(2);
        if (!apply_scope(channel, scope)) { status(header, 1); return; }
        configuration_ = value;
        enabled_ = enabled;
        if (!enabled_) transmissions_[0].clear();
        channel_ = channel;
        scope_ = scope;
        cursor_ = 0;
        next_advertisement_ = now_;
        reply(header, 6, advertise_property, value);
    }
    bool valid_configuration(const Bytes &value)
    {
        if (value.size() < 4 || (value.size() - 4) % 9) return false;
        if (value[0] > 1 || value[1] < 1 || value[1] > 11) return false;
        for (std::size_t i = 4; i < value.size(); i += 9)
            if (value[i] > 2) return false;
        return true;
    }
    bool apply_scope(uint8_t channel, uint16_t scope)
    {
        if ((scope != scope_ || channel != channel_) && !clear_learned()) return false;
        return set_channel(channel);
    }
    struct Fanout { Bytes wire; uint8_t header; std::size_t remaining; unsigned result = 0; };
    struct Transmission {
        Bytes mac, wire;
        uint8_t header;
        uint64_t expires;
        Fanout *fanout = nullptr;
        const Bytes &data() const { return fanout ? fanout->wire : wire; }
    };
    void finish_fanout(Fanout *batch, unsigned result)
    {
        if (!batch) return;
        batch->result = std::max(batch->result, result);
        if (!--batch->remaining) {
            auto header = batch->header;
            auto status_code = batch->result;
            fanout_.reset();
            status(header, status_code);
        }
    }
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
                return (entry.header || entry.fanout) && entry.expires <= now_;
            });
            if (found == queue.end()) continue;
            auto expired = std::move(*found);
            queue.erase(found);
            if (!expired.fanout) cancel_retries(expired);
            ++tx_drops_;
            if (expired.fanout) finish_fanout(expired.fanout, 12);
            else status(expired.header, 12);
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
        if (code == advertisement_code) return 0;
        if (ack_code(code)) return 1;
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
        radio_destination_ = entry.mac;
        radio_fanout_ = entry.fanout;
        bool success = radio_(entry.mac, entry.data());
        if (!async_radio_ || !success) {
            radio_inflight_ = false;
            radio_fanout_ = nullptr;
            finish_radio(entry.header, success);
            finish_fanout(entry.fanout, success ? 0 : 1);
        }
    }
    Endpoint routed_endpoint(const RadioFrame &frame)
    {
        Reader reader(frame.payload);
        uint8_t kind = 0;
        if (frame.function != topic_code) {
            if (!initial_request(frame.function))
                throw std::out_of_range("Unbound radio operation");
            reader.take(8);
            kind = frame.function == service_request ? 1 : 2;
        }
        return {kind, uint32_t(reader.number(4, true)), uint32_t(reader.number(4, true))};
    }
    std::set<Bytes> routed_destinations(uint32_t handle, const RadioFrame &frame)
    {
        if (!handle) return discovery_.destinations(routed_endpoint(frame), now_);
        if (frame.function == topic_code || initial_request(frame.function))
            throw std::out_of_range("A new exchange must use discovery");
        for (const auto &[mac, peer] : learned_)
            if (peer.handle == handle) return {mac};
        return {};
    }
    void transmit_routed(uint8_t header, const Bytes &value)
    {
        Reader reader(value);
        auto handle = reader.number(4);
        auto wire = reader.take(reader.number(2));
        if (reader.remaining() || wire.size() > 1470) { status(header, 3); return; }
        auto frame = parse_radio(wire);
        if (frame.source != mac_ || frame.scope != scope_) {
            status(header, 3); return;
        }
        auto destinations = routed_destinations(handle, frame);
        if (frame.function != topic_code) { routed_exchange(header, handle, destinations, wire, frame); return; }
        if (destinations.empty()) { status(header, 0); return; }
        if (fanout_ || queue_size() + destinations.size() > 50) {
            tx_drops_ += destinations.size();
            status(header, 12); return;
        }
        fanout_.emplace(Fanout{std::move(wire), header, destinations.size()});
        auto batch = &*fanout_;
        for (const auto &mac : destinations)
            transmissions_[3].push_back({mac, {}, 0, now_ + 500, batch});
    }
    void routed_exchange(uint8_t header, uint32_t handle, const std::set<Bytes> &destinations,
                         const Bytes &wire, const RadioFrame &frame)
    {
        if (destinations.size() != 1) { status(header, destinations.empty() ? 13 : 12); return; }
        if (queue_size() >= 50 || !reliable_capacity(frame)) { status(header, 12); return; }
        auto mac = *destinations.begin();
        if (!handle && !selected(mac, frame)) { status(header, 12); return; }
        submit(header, mac, wire, frame);
    }
    bool reliable_capacity(const RadioFrame &frame) const
    {
        return !(request_code(frame.function) || response_code(frame.function)) || pending_.size() < 50;
    }
    bool selected(const Bytes &mac, const RadioFrame &frame)
    {
        Reader reader(frame.payload);
        Bytes value = reader.take(8);
        value.insert(value.end(), mac.begin(), mac.end());
        number(value, learned_.at(mac).handle, 4);
        number(value, frame.function, 2);
        return serial_message(selected_property, value);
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
        Bytes value;
        if (routed_rx_) {
            auto peer = learned_.find(source);
            if (peer == learned_.end()) {
                if (!learn_peer(source)) { ++rx_drops_; return false; }
                peer = learned_.find(source);
            }
            number(value, peer->second.handle, 4);
        }
        value.insert(value.end(), source.begin(), source.end());
        const auto &destination = advertisement ? broadcast : mac_;
        value.insert(value.end(), destination.begin(), destination.end());
        value.push_back(uint8_t(rssi_));
        number(value, wire.size(), 2);
        value.insert(value.end(), wire.begin(), wire.end());
        bool accepted = serial_message(routed_rx_ ? routed_property : stream_property, value);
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
        pending_.erase(exchange_key(source, frame.payload, frame.function == response_ack));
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
        send(source, radio_frame(scope_, response ? response_ack : request_ack, mac_, id));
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
        send(broadcast, radio_frame(scope_, advertisement_code, mac_, Bytes(json.begin(), json.end())));
    }

    std::array<std::deque<Transmission>, 4> transmissions_;
    unsigned burst_ = 0;
    Bytes mac_;
    Radio radio_;
    Serial serial_;
    std::set<Bytes> peers_;
    Discovery discovery_;
    std::map<Bytes, LearnedPeer> learned_;
    uint32_t next_handle_ = 0, lease_ms_ = 5000;
    bool routed_rx_ = false;
    Bytes radio_destination_;
    bool async_radio_ = false, radio_inflight_ = false;
    uint8_t radio_header_ = 0;
    std::optional<Fanout> fanout_;
    Fanout *radio_fanout_ = nullptr;
    uint16_t peer_capacity_ = 20;
    int8_t rssi_ = -40;
    uint32_t phy_rate_ = 1000;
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
