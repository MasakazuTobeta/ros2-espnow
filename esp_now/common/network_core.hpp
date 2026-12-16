#pragma once

#include "radio.hpp"
#include "discovery.hpp"
#include <algorithm>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <deque>
#include <array>
#include <optional>
#include <tuple>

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
    NetworkCore(const NetworkCore &) = delete;
    NetworkCore &operator=(const NetworkCore &) = delete;

    std::function<bool(uint8_t)> set_channel = [](uint8_t) { return true; };
    std::function<bool(const Bytes &, bool)> change_peer = [](const Bytes &, bool) { return true; };
    std::function<bool(uint32_t, const std::set<Bytes> &)> set_rate =
        [](uint32_t, const std::set<Bytes> &) { return true; };
    std::function<unsigned(bool, ByteView, Bytes &)> transport_peers;
    void radio_complete(bool success) { radio_complete(success, now_); }
    void radio_complete(bool success, uint64_t completed_at)
    {
        if (!radio_inflight_) return;
        radio_inflight_ = false;
        if (radio_topic_key_) {
            auto it = topic_pending_.find(*radio_topic_key_);
            if (it != topic_pending_.end() && it->second.wire == radio_wire_) {
                auto &topic = it->second;
                topic.due = std::min(completed_at + topic.timing.interval, topic.timing.expires);
            }
            radio_topic_key_.reset();
        }
        radio_wire_.reset();
        finish_radio(radio_header_, success);
        auto batch = radio_fanout_;
        radio_fanout_ = nullptr;
        finish_fanout(batch, success ? 0 : 1);
    }
    void receive_drops(uint32_t count) { rx_drops_ += count; }
    // A platform transport can withdraw an individual endpoint immediately.
    void forget_transport_peer(const Bytes &mac)
    {
        if (!edit_peer(mac, false)) return;
        discovery_.forget(mac);
        auto peer = learned_.find(mac);
        if (peer != learned_.end()) {
            notify_expired(mac, peer->second);
            learned_.erase(peer);
        }
        erase_entries(pending_, [address = fixed_mac(mac)](const auto &entry) { return entry.first.mac == address; });
        discard_peer_transmissions(mac);
    }
    void usb(const Bytes &data)
    {
        uint8_t header = 0x80;
        try {
            Reader reader(data);
            header = reader.number(1);
            if ((header & 0xf0) != 0x80 || !(header & 15)) return;
            auto command = unpack(reader);
            auto property = unpack(reader);
            dispatch(header, command, property, reader.take_view(reader.remaining()));
        } catch (const std::out_of_range &) {
            status(header, 3);
        }
    }

    void receive(const Bytes &source, const Bytes &wire, int8_t rssi = -40)
    {
        receive(source, bytes_view(wire), rssi);
    }

    void receive(const Bytes &source, ByteView wire, int8_t rssi = -40)
    {
        try {
            if (wire.size() > radio_frame_limit) return;
            auto frame = parse_radio(wire);
            if (frame.source == source) receive_frame(frame, wire, rssi);
        } catch (const std::out_of_range &) {
            ++rx_drops_;
        }
    }

    // Adapters that derive the MAC from the validated wire frame can decode it once.
    bool receive_frame(const RadioFrame &frame, ByteView wire, int8_t rssi = -40)
    {
        if (wire.size() > radio_frame_limit || frame.scope != scope_) return false;
        try {
            ++rx_count_;
            rssi_ = rssi;
            dispatch_radio(frame.source, wire, frame);
            return true;
        } catch (const std::out_of_range &) {
            ++rx_drops_;
            return false;
        }
    }

    void update_time(uint64_t now)
    {
        now_ = now;
        erase_entries(duplicates_, [this](const auto &entry) { return entry.second.expires <= now_; });
        expire_topic_windows();
        expire_discovery();
    }
    uint64_t next_deadline() const
    {
        if (!radio_inflight_ && queue_size()) return now_;
        uint64_t due = topic_deadline();
        if (enabled_) due = std::min(due, next_advertisement_);
        for (const auto &entry : pending_) due = std::min(due, entry.second.due);
        for (const auto &entry : duplicates_) due = std::min(due, entry.second.expires);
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
            if (!advertise()) ++tx_drops_;
        }
        retry();
        retry_topics();
        drain();
    }

private:
    void dispatch_radio(const Bytes &source, ByteView wire, const RadioFrame &frame)
    {
        if (frame.function == advertisement_code) {
            if (learn_advertisement(source, frame.payload)) forward(source, wire, true);
        } else if (ack_code(frame.function)) {
            acknowledge(source, frame);
        } else if (acknowledged_sample(frame.function)) {
            receive_topic(source, wire, frame);
        } else if (is_exchange(frame.function)) {
            if (!learn_peer(source)) { ++rx_drops_; return; }
            reliable_receive(source, wire, frame);
        } else forward(source, wire, false);
    }
    enum Queue { advertisements, acknowledgments, exchanges, streams, queue_count };
    static constexpr std::size_t tx_capacity = 50;
    static constexpr uint64_t queue_timeout_ms = 500;
    static constexpr std::size_t pending_exchange_limit = 50;
    static constexpr uint64_t exchange_retry_ms = 100;
    static constexpr unsigned exchange_attempt_limit = 4;
    static constexpr unsigned exchange_burst_limit = 4;
    static constexpr std::size_t descriptors_per_advertisement = 29;

    using Wire = std::shared_ptr<const Bytes>;
    struct AckKey {
        Mac mac;
        std::array<uint8_t, 8> id;
        bool response;

        AckKey(const Mac &address, ByteView bytes, bool reply = false)
            : mac(address), response(reply)
        {
            if (bytes.size() != id.size()) throw std::out_of_range("ACK ID length");
            std::copy(bytes.begin(), bytes.end(), id.begin());
        }
        bool operator<(const AckKey &other) const
        { return std::tie(mac, id, response) < std::tie(other.mac, other.id, other.response); }
        Bytes address() const { return Bytes(mac.begin(), mac.end()); }
    };
    struct Pending { Wire wire; uint64_t due; unsigned attempts; };
    static constexpr std::size_t topic_pending_limit = 128;
    static constexpr std::size_t topic_window_limit = 256;
    static constexpr unsigned topic_attempt_limit = 3;
    static constexpr uint64_t topic_window_idle_ms = 5000;
    using GoalId = std::array<uint8_t, 16>;
    using Stream = std::pair<uint64_t, std::optional<GoalId>>;
    using TopicSource = std::tuple<uint64_t, Stream, uint32_t>;

    static Stream sample_stream(uint16_t function, Reader &reader)
    {
        Stream stream{reader.number(8, true), std::nullopt};
        if (function == acknowledged_feedback_code) {
            reader.take_view(4);  // CDR encapsulation precedes FeedbackMessage.goal_id.
            const auto uuid = reader.take_view(16);
            std::copy(uuid.begin(), uuid.end(), stream.second.emplace().begin());
        }
        return stream;
    }

    struct TopicWindow {
        uint32_t newest = 0;
        uint64_t seen = 0;
        uint64_t expires = 0;

        bool contains(uint32_t sequence) const
        {
            if (!seen || sequence > newest) return false;
            const auto distance = newest - sequence;
            return distance >= 64 || (seen & (uint64_t{1} << distance));
        }

        void record(uint32_t sequence)
        {
            if (sequence > newest) {
                const auto distance = sequence - newest;
                seen = distance < 64 ? seen << distance : 0;
                newest = sequence;
            }
            seen |= uint64_t{1} << (newest - sequence);
        }
    };
    void expire_topic_windows()
    {
        if (now_ < next_topic_sweep_) return;
        erase_entries(topic_windows_, [this](const auto &entry) { return entry.second.expires <= now_; });
        next_topic_sweep_ = topic_windows_.empty() ? UINT64_MAX : now_ + 1000;
    }
    struct TopicTiming { uint64_t interval, expires; };
    struct TopicPending {
        Wire wire;
        TopicTiming timing;
        Stream stream;
        uint64_t due = UINT64_MAX;
        unsigned attempts = 0;
        bool queued = true;
    };
    uint64_t topic_deadline() const
    {
        auto due = next_topic_sweep_;
        for (const auto &entry : topic_pending_) due = std::min(due, entry.second.due);
        return due;
    }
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
    bool learn_advertisement(const Bytes &mac, ByteView payload)
    {
        auto descriptors = parse_descriptors(payload);
        const auto address = fixed_mac(mac);
        if (!discovery_.fits(address, descriptors) || !learn_peer(mac)) { ++rx_drops_; return false; }
        discovery_.merge(address, descriptors, now_ + lease_ms_);
        return true;
    }
    bool peer_busy(const Bytes &mac) const
    {
        if (radio_inflight_ && radio_destination_ == mac) return true;
        for (const auto &queue : transmissions_)
            for (const auto &entry : queue)
                if (entry.mac == mac) return true;
        const auto address = fixed_mac(mac);
        for (const auto &entry : pending_)
            if (entry.first.mac == address) return true;
        for (const auto &entry : topic_pending_)
            if (entry.first.mac == address) return true;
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
        discovery_.visit(endpoint, now_, [&](const Mac &mac, uint64_t expires) {
            ++value[0];
            value.insert(value.end(), mac.begin(), mac.end());
            number(value, learned_.at(Bytes(mac.begin(), mac.end())).handle, 4);
            number(value, expires - now_, 4);
        });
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
    void dispatch(uint8_t header, uint32_t command, uint32_t property, ByteView input)
    {
        if (command == 3 && property == stream_property) { transmit(header, input); return; }
        if (command == 3 && property == routed_property) { transmit_routed(header, input); return; }
        const Bytes value(input.begin(), input.end());
        if (command == 2) { get(header, property, value); return; }
        if (property == peers_property) { peer_edit(header, command, value); return; }
        if (command != 3) { status(header, 2); return; }
        set(header, property, value);
    }
    void set(uint8_t header, uint32_t property, const Bytes &value)
    {
        if (property == transport_peers_property) { access_transport_peers(header, true, value); return; }
        if (property == routes_property) {
            if (!value.empty()) { status(header, 3); return; }
            purge_peers(header, routes_property);
            return;
        }
        if (property == advertise_property) { configure(header, value); return; }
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
        if (property == transport_peers_property) { access_transport_peers(header, false, request); return; }
        if (property == routes_property) { query_routes(header, request); return; }
        if (!request.empty()) { status(header, 3); return; }
        if (property == rate_property) {
            Bytes value;
            number(value, phy_rate_, 4);
            reply(header, 6, property, value);
            return;
        }
        if (property == routed_property) { reply(header, 6, property, {routed_encoding_version}); return; }
        if (property == discovery_property) {
            Bytes value;
            number(value, lease_ms_, 4);
            value.push_back(routed_rx_);
            reply(header, 6, property, value);
            return;
        }
        get_standard(header, property, request);
    }
    void access_transport_peers(uint8_t header, bool edit, const Bytes &request)
    {
        Bytes value;
        const auto result = transport_peers ? transport_peers(edit, bytes_view(request), value) : 2;
        if (edit || result) status(header, result);
        else reply(header, 6, transport_peers_property, value);
    }
    void get_standard(uint8_t header, uint32_t property, const Bytes &request)
    {
        if (!request.empty()) { status(header, 3); return; }
        Bytes value;
        if (property == info_property) {
            number(value, 1, 2);
            value.insert(value.end(), mac_.begin(), mac_.end());
            number(value, radio_frame_limit, 2);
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
        if (insert) peers_.insert(mac);
        else {
            peers_.erase(mac);
            erase_entries(topic_pending_, [address = fixed_mac(mac)](const auto &entry) { return entry.first.mac == address; });
        }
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
        if (!enabled_) transmissions_[advertisements].clear();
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
    struct Fanout { uint8_t header; std::size_t remaining; unsigned result = 0; };
    struct Transmission {
        Bytes mac;
        Wire wire;
        uint8_t header;
        uint64_t expires;
        Fanout *fanout = nullptr;
        std::optional<AckKey> topic_key;
        bool final_topic_retry = false;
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
    void discard_peer_transmissions(const Bytes &mac)
    {
        for (auto &queue : transmissions_) {
            for (auto it = queue.begin(); it != queue.end();) {
                if (it->mac != mac) { ++it; continue; }
                auto entry = std::move(*it);
                it = queue.erase(it);
                ++tx_drops_;
                if (entry.fanout) finish_fanout(entry.fanout, 1);
                else if (entry.header) status(entry.header, 1);
            }
        }
    }
    void cancel_retries(const Transmission &entry)
    {
        const auto address = fixed_mac(entry.mac);
        for (auto it = pending_.begin(); it != pending_.end();) {
            if (it->first.mac == address && *it->second.wire == *entry.wire)
                it = pending_.erase(it);
            else ++it;
        }
        for (auto &queue : transmissions_)
            queue.erase(std::remove_if(queue.begin(), queue.end(), [&](const auto &queued) {
                return !queued.header && queued.wire && queued.mac == entry.mac && *queued.wire == *entry.wire;
            }), queue.end());
    }
    void expire_queued()
    {
        for (auto &queue : transmissions_) {
            auto found = std::find_if(queue.begin(), queue.end(), [&](const auto &entry) {
                return (entry.header || entry.fanout || entry.final_topic_retry) && entry.expires <= now_;
            });
            if (found == queue.end()) continue;
            auto expired = std::move(*found);
            queue.erase(found);
            ++tx_drops_;
            if (expired.final_topic_retry) continue;
            if (expired.topic_key) topic_pending_.erase(*expired.topic_key);
            if (!expired.fanout) cancel_retries(expired);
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
    static Queue priority(ByteView wire)
    {
        const auto code = uint16_t(wire.at(2)) << 8 | wire.at(3);
        if (code == advertisement_code) return advertisements;
        if (ack_code(code)) return acknowledgments;
        if (is_exchange(code)) return exchanges;
        return streams;
    }
    Queue next_group()
    {
        if (!transmissions_[advertisements].empty()) return advertisements;
        if (!transmissions_[acknowledgments].empty()) return acknowledgments;
        const bool stream_waiting = !transmissions_[streams].empty();
        if (!transmissions_[exchanges].empty() && (!stream_waiting || burst_ < exchange_burst_limit)) {
            ++burst_;
            return exchanges;
        }
        if (!stream_waiting) return queue_count;
        burst_ = 0;
        return streams;
    }
    bool send(const Bytes &mac, Bytes wire)
    {
        return send(mac, std::make_shared<const Bytes>(std::move(wire)));
    }
    bool send(Bytes mac, const Wire &wire, uint8_t header = 0, std::optional<AckKey> topic_key = {})
    {
        if (queue_size() >= tx_capacity) { ++tx_drops_; return false; }
        auto group = priority(bytes_view(*wire));
        transmissions_[group].push_back({std::move(mac), wire, header, header ? now_ + queue_timeout_ms : UINT64_MAX,
                                         nullptr, topic_key});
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
        if (group == queue_count) return;
        auto entry = std::move(transmissions_[group].front());
        transmissions_[group].pop_front();
        if (entry.final_topic_retry) {
            if (!valid_final_retry(entry)) { ++tx_drops_; return; }
            entry.topic_key.reset();  // Cancellation ends at transport handoff.
        }
        if (!begin_topic_attempt(entry.topic_key)) { finish_fanout(entry.fanout, 1); return; }
        radio_inflight_ = true;
        radio_header_ = entry.header;
        radio_destination_ = entry.mac;
        radio_fanout_ = entry.fanout;
        radio_topic_key_ = entry.topic_key;
        radio_wire_ = std::move(entry.wire);
        const bool success = radio_(entry.mac, *radio_wire_);
        if (!async_radio_ || !success) radio_complete(success);
    }
    bool valid_final_retry(const Transmission &entry) const
    {
        return now_ < entry.expires && peers_.count(entry.mac);
    }
    Endpoint routed_endpoint(const RadioFrame &frame)
    {
        Reader reader(frame.payload);
        uint8_t kind = 0;
        if (frame.function == acknowledged_topic_code) reader.take_view(8);
        else if (frame.function != topic_code) {
            if (!initial_request(frame.function))
                throw std::out_of_range("Unbound radio operation");
            reader.take(8);
            kind = frame.function == service_request ? 1 : 2;
        }
        return {kind, uint32_t(reader.number(4, true)), uint32_t(reader.number(4, true))};
    }
    Destinations routed_destinations(uint32_t handle, const RadioFrame &frame)
    {
        if (!handle) return discovery_.destinations(routed_endpoint(frame), now_);
        if (topic_data_code(frame.function) || initial_request(frame.function))
            throw std::out_of_range("A new exchange must use discovery");
        for (const auto &[mac, peer] : learned_)
            if (peer.handle == handle) return {fixed_mac(mac)};
        return {};
    }
    void transmit_routed(uint8_t header, ByteView value)
    {
        Reader reader(value);
        auto handle = reader.number(4);
        auto wire = reader.take_view(reader.number(2));
        if (wire.size() > radio_frame_limit) { status(header, 3); return; }
        auto frame = parse_radio(wire);
        if (frame.source != mac_ || frame.scope != scope_) {
            status(header, 3); return;
        }
        auto timing = read_topic_timing(reader, frame.function);
        auto destinations = routed_destinations(handle, frame);
        if (frame.function == acknowledged_feedback_code && destinations.empty()) {
            status(header, 13);
            return;
        }
        if (!topic_data_code(frame.function) && frame.function != acknowledged_feedback_code) {
            routed_exchange(header, handle, destinations, wire, frame);
            return;
        }
        queue_topic(header, wire, frame, destinations, timing);
    }
    TopicTiming read_topic_timing(Reader &reader, uint16_t function) const
    {
        if (!reader.remaining()) return {default_topic_retry_ms, UINT64_MAX};
        if (!acknowledged_sample(function) || reader.remaining() != 5)
            throw std::out_of_range("Routed Topic timing");
        const auto interval = reader.number(1);
        const auto remaining = reader.number(4);
        if (!interval || interval > default_topic_retry_ms || !remaining)
            throw std::out_of_range("Routed Topic lifetime");
        return {interval, now_ + remaining};
    }
    void queue_topic(uint8_t header, ByteView wire, const RadioFrame &frame,
                     const Destinations &destinations,
                     TopicTiming timing = {default_topic_retry_ms, UINT64_MAX})
    {
        const auto id = acknowledged_sample(frame.function) ? frame.payload.substr(0, 8) : ByteView{};
        Reader endpoint(frame.payload.substr(id.size()));
        const auto stream = sample_stream(frame.function, endpoint);
        auto result = prepare_topic(stream, id, destinations);
        if (result) { status(header, result); return; }
        if (destinations.empty()) { status(header, 0); return; }
        auto owned_wire = std::make_shared<const Bytes>(wire.begin(), wire.end());
        fanout_.emplace(Fanout{header, destinations.size()});
        for (const auto &address : destinations) {
            Bytes mac(address.begin(), address.end());
            std::optional<AckKey> key;
            if (!id.empty()) {
                key.emplace(address, id);
                topic_pending_.emplace(*key, TopicPending{owned_wire, timing, stream});
            }
            auto expires = std::min(now_ + queue_timeout_ms, timing.expires);
            transmissions_[streams].push_back({std::move(mac), owned_wire, 0, expires, &*fanout_, std::move(key)});
        }
    }
    unsigned prepare_topic(const Stream &stream, ByteView id, const Destinations &destinations)
    {
        if (!id.empty() && !fresh_topic(id, destinations)) return 3;
        if (fanout_ && !destinations.empty()) {
            tx_drops_ += destinations.size();
            return 12;
        }
        auto final = take_final_topic_retries(stream, destinations);
        if (destinations.empty()) return 0;
        const auto needed = queue_size() + destinations.size();
        if (needed > tx_capacity ||
            (!id.empty() && topic_pending_.size() + destinations.size() > topic_pending_limit)) {
            tx_drops_ += destinations.size();
            return 12;
        }
        const auto slots = std::min(final.size(), tx_capacity - needed);
        for (std::size_t i = 0; i < slots; ++i) transmissions_[streams].push_back(std::move(final[i]));
        return 0;
    }
    std::vector<Transmission> take_final_topic_retries(const Stream &stream, const Destinations &destinations)
    {
        std::vector<Transmission> final;
        const auto previous = topic_pending_.size();
        for (auto it = topic_pending_.begin(); it != topic_pending_.end();) {
            const auto &sample = it->second;
            if (sample.stream != stream || !sample.attempts) { ++it; continue; }
            const auto expires = std::min(now_ + queue_timeout_ms, sample.timing.expires);
            if (eligible_final_retry(it->first.mac, sample, expires, destinations))
                final.push_back({it->first.address(), sample.wire, 0, expires, nullptr, it->first, true});
            it = topic_pending_.erase(it);
        }
        if (topic_pending_.size() != previous) remove_stale_topic_retries();
        return final;
    }
    bool eligible_final_retry(const Mac &mac, const TopicPending &sample, uint64_t expires,
                              const Destinations &destinations) const
    {
        return sample.attempts < topic_attempt_limit && now_ < expires &&
               std::binary_search(destinations.begin(), destinations.end(), mac) &&
               !(radio_wire_ == sample.wire && fixed_mac(radio_destination_) == mac);
    }
    void remove_stale_topic_retries()
    {
        auto &queue = transmissions_[streams];
        queue.erase(std::remove_if(queue.begin(), queue.end(), [&](const Transmission &entry) {
            return !entry.fanout && !entry.final_topic_retry && entry.topic_key &&
                   !topic_pending_.count(*entry.topic_key);
        }), queue.end());
    }
    void routed_exchange(uint8_t header, uint32_t handle, const Destinations &destinations,
                         ByteView wire, const RadioFrame &frame)
    {
        if (destinations.size() != 1) { status(header, destinations.empty() ? 13 : 12); return; }
        if (queue_size() >= tx_capacity ||
            (is_exchange(frame.function) && pending_.size() >= pending_exchange_limit)) {
            status(header, 12);
            return;
        }
        const auto &address = destinations.front();
        const Bytes mac(address.begin(), address.end());
        if (!handle && !selected(mac, frame)) { status(header, 12); return; }
        submit(header, mac, wire, frame);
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
    void transmit(uint8_t header, ByteView value)
    {
        Reader reader(value);
        auto mac = reader.take(6);
        auto length = reader.number(2);
        auto wire = reader.take_view(length);
        if (reader.remaining() || wire.size() > radio_frame_limit) { status(header, 3); return; }
        auto frame = parse_radio(wire);
        if (frame.source != mac_ || frame.scope != scope_) { status(header, 3); return; }
        if (mac != broadcast && !peers_.count(mac)) { status(header, 13); return; }
        if (acknowledged_sample(frame.function)) {
            if (mac == broadcast || frame.payload.size() < 16) { status(header, 3); return; }
            queue_topic(header, wire, frame, {fixed_mac(mac)});
            return;
        }
        submit(header, mac, wire, frame);
    }
    void submit(uint8_t header, const Bytes &mac, ByteView wire, const RadioFrame &frame)
    {
        const bool reliable = is_exchange(frame.function);
        if (reliable && frame.payload.size() < 8) { status(header, 3); return; }
        if (reliable && pending_.size() >= pending_exchange_limit) { status(header, 12); return; }
        if (queue_size() >= tx_capacity) {
            ++tx_drops_;
            status(header, 12);
            return;
        }
        auto owned_wire = std::make_shared<const Bytes>(wire.begin(), wire.end());
        if (!send(mac, owned_wire, header)) { status(header, 12); return; }
        if (reliable) track(mac, owned_wire, frame);
    }
    void track(const Bytes &mac, const Wire &wire, const RadioFrame &frame)
    {
        AckKey key(fixed_mac(mac), frame.payload.substr(0, 8), response_code(frame.function));
        pending_[key] = {wire, now_ + exchange_retry_ms, 1};
    }
    bool forward(const Bytes &source, ByteView wire, bool advertisement)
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
        bool accepted = serial_message(routed_rx_ ? routed_property : stream_property, value, wire);
        if (!accepted) ++rx_drops_;
        return accepted;
    }
    bool serial_message(uint32_t property, const Bytes &value, ByteView body = {})
    {
        Bytes message{0x80};
        message.reserve(6 + value.size() + body.size());
        packed(message, 6);
        packed(message, property);
        message.insert(message.end(), value.begin(), value.end());
        message.insert(message.end(), body.begin(), body.end());
        return serial_(message);
    }
    void acknowledge_topic(const AckKey &key)
    {
        auto it = topic_pending_.find(key);
        if (it != topic_pending_.end() && it->second.attempts) {
            const bool queued = it->second.queued;
            topic_pending_.erase(it);
            if (!queued) return;
        }
        // A superseded sample keeps its key only in the transmit queue.
        auto &queue = transmissions_[streams];
        auto retry = std::find_if(queue.begin(), queue.end(), [&](const Transmission &entry) {
            return !entry.fanout && entry.topic_key && entry.topic_key->mac == key.mac &&
                   entry.topic_key->id == key.id;
        });
        if (retry != queue.end()) queue.erase(retry);
    }
    void acknowledge(const Bytes &source, const RadioFrame &frame)
    {
        if (frame.payload.size() != 8) return;
        AckKey key(fixed_mac(source), frame.payload, frame.function == response_ack);
        if (frame.function == topic_ack) acknowledge_topic(key);
        else pending_.erase(key);
    }
    bool fresh_topic(ByteView id, const Destinations &destinations) const
    {
        return std::none_of(destinations.begin(), destinations.end(), [&](const Mac &mac) {
            return topic_pending_.count(AckKey(mac, id));
        });
    }
    void receive_topic(const Bytes &source, ByteView wire, const RadioFrame &frame)
    {
        if (frame.payload.size() < 16) throw std::out_of_range("Topic sample header");
        if (!learn_peer(source)) { ++rx_drops_; return; }
        Reader reader(frame.payload);
        const auto session = uint32_t(reader.number(4, true));
        const auto sequence = uint32_t(reader.number(4, true));
        const TopicSource stream{Reader(source).number(6, true), sample_stream(frame.function, reader), session};
        if (!accept_topic(stream, sequence, source, wire)) return;
        send(source, radio_frame(scope_, topic_ack, mac_, Reader(frame.payload).take(8)));
    }
    bool accept_topic(const TopicSource &stream, uint32_t sequence, const Bytes &source, ByteView wire)
    {
        auto found = topic_windows_.find(stream);
        if (found != topic_windows_.end() && found->second.contains(sequence)) return true;
        if (found == topic_windows_.end() && topic_windows_.size() >= topic_window_limit) {
            ++rx_drops_;
            return false;
        }
        if (!forward(source, wire, false)) return false;
        if (found == topic_windows_.end()) found = topic_windows_.try_emplace(stream).first;
        found->second.record(sequence);
        found->second.expires = now_ + topic_window_idle_ms;
        if (next_topic_sweep_ == UINT64_MAX) next_topic_sweep_ = found->second.expires;
        return true;
    }
    bool begin_topic_attempt(const std::optional<AckKey> &key)
    {
        if (!key) return true;
        auto it = topic_pending_.find(*key);
        if (it == topic_pending_.end()) return false;
        auto &topic = it->second;
        if (now_ >= topic.timing.expires) {
            topic_pending_.erase(it);
            ++tx_drops_;
            return false;
        }
        ++topic.attempts;
        topic.queued = false;
        topic.due = topic.timing.expires;  // Only lifespan runs during transmission.
        return true;
    }
    void retry_topics()
    {
        bool expired_retry = false;
        for (auto it = topic_pending_.begin(); it != topic_pending_.end();) {
            auto &entry = it->second;
            if (entry.due > now_) { ++it; continue; }
            if (entry.queued || entry.attempts >= topic_attempt_limit || now_ >= entry.timing.expires) {
                expired_retry |= entry.queued;
                ++tx_drops_;
                it = topic_pending_.erase(it);
            } else if (!send(it->first.address(), entry.wire, 0, it->first)) {
                it = topic_pending_.erase(it);
            } else {
                entry.queued = true;
                entry.due = std::min(now_ + entry.timing.interval, entry.timing.expires);
                ++it;
            }
        }
        if (expired_retry) remove_stale_topic_retries();
    }
    void reliable_receive(const Bytes &source, ByteView wire, const RadioFrame &frame)
    {
        if (frame.payload.size() < 8) return;
        Bytes id(frame.payload.begin(), frame.payload.begin() + 8);
        bool response = response_code(frame.function);
        if (!accept_exchange(source, wire, response, Reader(id).number(8, true))) return;
        send(source, radio_frame(scope_, response ? response_ack : request_ack, mac_, id));
    }
    // Each aligned block keeps the full session and the upper 26 sequence bits.
    using ReceiptKey = std::tuple<uint64_t, uint64_t, bool>;
    struct Receipts { uint64_t seen = 0; uint64_t expires = 0; };

    bool accept_exchange(const Bytes &source, ByteView wire, bool response, uint64_t id)
    {
        const ReceiptKey key{Reader(source).number(6, true), id >> 6, response};
        const auto bit = uint64_t{1} << (id & 63);
        auto block = duplicates_.find(key);
        if (block != duplicates_.end() && (block->second.seen & bit)) return true;
        if (block == duplicates_.end() && duplicates_.size() * 5 > duplicate_capacity * 4) return false;
        if (!forward(source, wire, false)) return false;
        if (block == duplicates_.end()) block = duplicates_.try_emplace(key).first;
        block->second.seen |= bit;
        block->second.expires = now_ + 2000;
        return true;
    }
    void retry()
    {
        for (auto it = pending_.begin(); it != pending_.end();) {
            auto &entry = it->second;
            if (entry.due > now_) { ++it; continue; }
            if (entry.attempts >= exchange_attempt_limit) {
                const auto &key = it->first;
                Bytes event = key.address();
                event.insert(event.end(), key.id.begin(), key.id.end());
                event.push_back(key.response);
                serial_message(timeout_property, event);
                it = pending_.erase(it);
            } else {
                send(it->first.address(), entry.wire);
                entry.due = now_ + exchange_retry_ms;
                ++entry.attempts;
                ++it;
            }
        }
    }
    static std::array<char, 9> descriptor_hex(uint32_t value)
    {
        std::array<char, 9> hex{};
        for (std::size_t i = 8; i > 0; --i, value >>= 4)
            hex[i - 1] = "0123456789abcdef"[value & 15];
        return hex;
    }

    static bool append_descriptor(cJSON *group, Reader reader)
    {
        const auto name = descriptor_hex(reader.number(4));
        const auto type = descriptor_hex(reader.number(4));
        auto *entry = cJSON_CreateObject();
        if (!entry) return false;
        if (!cJSON_AddItemToArray(group, entry)) {
            cJSON_Delete(entry);
            return false;
        }
        return cJSON_AddStringToObject(entry, "name_hash", name.data()) &&
               cJSON_AddStringToObject(entry, "type_hash", type.data());
    }

    bool advertise()
    {
        const std::size_t count = (configuration_.size() - 4) / 9;
        std::unique_ptr<cJSON, decltype(&cJSON_Delete)> root(cJSON_CreateObject(), cJSON_Delete);
        if (!root) return false;
        const std::array groups{cJSON_AddArrayToObject(root.get(), "topics"),
                                cJSON_AddArrayToObject(root.get(), "services"),
                                cJSON_AddArrayToObject(root.get(), "actions")};
        if (std::find(groups.begin(), groups.end(), nullptr) != groups.end()) return false;
        auto cursor = cursor_;
        for (std::size_t n = 0; n < std::min(count, descriptors_per_advertisement); ++n) {
            const auto index = 4 + cursor * 9;
            if (!append_descriptor(groups[configuration_[index]],
                                   Reader(bytes_view(configuration_).substr(index + 1)))) return false;
            cursor = (cursor + 1) % count;
        }
        // cJSON requires up to five bytes of extra output space.
        std::array<char, radio_frame_limit + 5> json;
        if (!cJSON_PrintPreallocated(root.get(), json.data(), json.size(), false)) return false;
        root.reset();
        const auto length = std::char_traits<char>::length(json.data());
        if (length + radio_envelope_size > radio_frame_limit) return false;
        send(broadcast, radio_frame(scope_, advertisement_code, mac_, Bytes(json.data(), json.data() + length)));
        cursor_ = cursor;
        return true;
    }

    std::array<std::deque<Transmission>, queue_count> transmissions_;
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
    Wire radio_wire_;
    std::optional<AckKey> radio_topic_key_;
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
    std::map<AckKey, Pending> pending_;
    std::map<ReceiptKey, Receipts> duplicates_;
    std::map<AckKey, TopicPending> topic_pending_;
    std::map<TopicSource, TopicWindow> topic_windows_;
    uint64_t next_topic_sweep_ = UINT64_MAX;
    uint32_t tx_ok_ = 0, tx_failed_ = 0, rx_count_ = 0, tx_drops_ = 0, rx_drops_ = 0;
};
}
