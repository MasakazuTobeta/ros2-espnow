#include "../../esp_now/common/network_core.hpp"
#include <stdexcept>

using bridge::Bytes;
void require(bool value) { if (!value) throw std::runtime_error("Radio transmission regression"); }

Bytes command(unsigned operation, unsigned property, const Bytes &value = {})
{
    Bytes out{0x81};
    bridge::packed(out, operation);
    bridge::packed(out, property);
    out.insert(out.end(), value.begin(), value.end());
    return out;
}

struct Rig {
    Bytes local{2,0,0,0,0,1}, first{2,0,0,0,0,2}, second{2,0,0,0,0,3};
    std::vector<Bytes> replies, sent;
    std::vector<uint16_t> functions;
    Bytes topic_ids;
    std::vector<const uint8_t *> storage;
    bool accepted = true, serial_accepted = true;
    bridge::NetworkCore core{local, [&](const auto &mac, const auto &wire) {
        sent.push_back(mac);
        const auto frame = bridge::parse_radio(wire);
        functions.push_back(frame.function);
        if (bridge::acknowledged_sample(frame.function)) topic_ids.push_back(frame.payload[0]);
        storage.push_back(wire.data());
        return accepted;
    }, [&](const auto &value) {
        if (!serial_accepted) return false;
        replies.push_back(value);
        return true;
    }, true, bridge::native_peer_capacity};
    Rig()
    {
        learn(first);
        learn(second);
        replies.clear();
    }
    void learn(const Bytes &mac)
    {
        std::string json = "{\"topics\":[{\"name_hash\":\"7d7d7d7d\",\"type_hash\":\"7d7d7d7d\"}]}";
        core.receive(mac, bridge::radio_frame(0, 0x101, mac, Bytes(json.begin(), json.end())), bridge::Delivery::broadcast);
    }
    Bytes batch(Bytes wire = {}, uint32_t handle = 0)
    {
        if (wire.empty()) wire = bridge::radio_frame(0, 0x201, local, Bytes(1024, 125));
        Bytes value;
        bridge::number(value, handle, 4);
        bridge::number(value, wire.size(), 2);
        value.insert(value.end(), wire.begin(), wire.end());
        return command(3, bridge::routed_property, value);
    }
    void status(unsigned expected) { require(replies == std::vector<Bytes>{{0x81,6,0,uint8_t(expected)}}); }
};

void shared_frame_and_single_completion()
{
    Rig rig;
    rig.core.usb(rig.batch());
    rig.core.tick(1);
    require(rig.sent == std::vector<Bytes>{rig.first} && rig.replies.empty());
    rig.core.tick(2);
    require(rig.sent.size() == 1);
    rig.core.radio_complete(false);
    require(rig.replies.empty());
    rig.core.tick(3);
    require(rig.sent == std::vector<Bytes>({rig.first, rig.second}));
    require(rig.storage[0] == rig.storage[1]);
    rig.core.radio_complete(true);
    rig.status(1);
    rig.core.radio_complete(true);
    rig.status(1);
}

void submission_failure_does_not_stall_batch()
{
    Rig rig;
    rig.accepted = false;
    rig.core.usb(rig.batch());
    rig.core.tick(1);
    require(rig.replies.empty());
    rig.core.tick(2);
    rig.status(1);
    require(rig.sent.size() == 2);
}

void malformed_batches_are_atomic()
{
    Rig rig;
    auto invalid_crc = bridge::radio_frame(0, 0x201, rig.local, Bytes(16));
    invalid_crc.back() ^= 1;
    std::vector<Bytes> invalid{
        rig.batch({}, 1),
        rig.batch(bridge::radio_frame(1, 0x201, rig.local, Bytes(16))),
        rig.batch(bridge::radio_frame(0, 0x201, rig.first, Bytes(16))),
        rig.batch(invalid_crc),
        rig.batch(bridge::radio_frame(0, 0x201, rig.local, Bytes(1470)))};
    auto truncated = rig.batch();
    truncated.pop_back();
    invalid.push_back(truncated);
    for (const auto &request : invalid) {
        rig.replies.clear();
        rig.core.usb(request);
        rig.core.tick(1);
        rig.status(3);
        require(rig.sent.empty());
    }
}

void capacity_is_per_destination_and_atomic()
{
    Rig rig;
    auto wire = bridge::radio_frame(0, 0x201, rig.local, Bytes(16));
    auto value = rig.first;
    bridge::number(value, wire.size(), 2);
    value.insert(value.end(), wire.begin(), wire.end());
    for (unsigned i = 0; i < 49; ++i) rig.core.usb(command(3, bridge::stream_property, value));
    rig.core.usb(rig.batch());
    rig.status(12);
    rig.core.usb(command(5, bridge::peers_property, rig.second));
    rig.replies.clear();
    rig.core.usb(rig.batch());
    require(rig.replies.empty());
    rig.core.usb(rig.batch());
    rig.status(12);
}

void expiry_preserves_newer_batches_and_inflight_storage()
{
    Rig rig;
    rig.core.usb(rig.batch());
    rig.core.tick(1);
    rig.core.update_time(400);
    auto newer = rig.batch();
    newer[0] = 0x82;
    rig.core.usb(newer);
    require(rig.replies == std::vector<Bytes>{{0x82,6,0,12}});
    rig.replies.clear();
    rig.core.tick(501);
    require(rig.sent.size() == 1 && rig.replies.empty());
    require(rig.storage[0][bridge::radio_envelope_size] == 125);
    rig.core.radio_complete(true);
    rig.status(12);
    rig.core.usb(newer);
    rig.core.tick(502);
    rig.core.radio_complete(true);
    rig.core.tick(503);
    rig.core.radio_complete(true);
    require(rig.sent.size() == 3);
    require(rig.replies == std::vector<Bytes>({{0x81,6,0,12}, {0x82,6,0,0}}));
    for (unsigned now = 504; now < 1000; ++now) rig.core.tick(now);
    require(rig.sent.size() == 3);
}

void maximum_batch_fits_one_usb_frame()
{
    Rig rig;
    std::vector<Bytes> targets;
    rig.core.usb(command(3, bridge::peers_property));
    for (unsigned i = 0; i < bridge::native_peer_capacity; ++i) {
        Bytes mac{2,0,0,0,1,uint8_t(i)};
        rig.learn(mac);
        targets.push_back(mac);
    }
    rig.replies.clear();
    auto wire = bridge::radio_frame(0, 0x201, rig.local, Bytes(1456, 125));
    auto request = rig.batch(wire);
    require(request.size() < 2048 && wire.size() == 1470);
    require(bridge::hdlc(request).size() > 2048);
    rig.core.usb(request);
    for (unsigned i = 1; i <= bridge::native_peer_capacity; ++i) {
        rig.core.tick(i);
        rig.core.radio_complete(true);
    }
    require(rig.sent.size() == bridge::native_peer_capacity);
    rig.status(0);
}

void advertisements_and_acks_keep_priority()
{
    Rig rig;
    rig.core.usb(command(3, bridge::advertise_property, {1,1,0,0}));
    rig.core.usb(rig.batch());
    rig.core.receive(rig.first, bridge::radio_frame(0, 0x301, rig.first, Bytes(16)));
    rig.replies.clear();
    for (unsigned i = 1; i <= 4; ++i) {
        rig.core.tick(i);
        rig.core.radio_complete(true);
    }
    require(rig.functions == std::vector<uint16_t>({0x101,0x501,0x201,0x201}));
    rig.status(0);
}

void retry_only_the_unacknowledged_destination()
{
    Rig rig;
    const Bytes id(8, 0);
    Bytes payload = id;
    payload.insert(payload.end(), 8, 125);
    rig.core.usb(rig.batch(bridge::radio_frame(0, bridge::acknowledged_topic_code, rig.local, payload)));
    rig.core.tick(1);
    rig.core.radio_complete(true);
    rig.core.tick(2);
    rig.core.radio_complete(true);
    rig.status(0);
    auto ack = [&](const Bytes &mac, uint16_t code, const Bytes &value) {
        rig.core.receive(mac, bridge::radio_frame(0, code, mac, value));
    };
    ack(rig.first, bridge::topic_ack, id);
    auto different = id;
    different.back() ^= 1;
    ack(rig.second, bridge::topic_ack, different);
    ack(rig.second, bridge::topic_ack, Bytes(7, 0));
    ack(rig.second, bridge::topic_ack, Bytes(9, 0));
    ack(rig.second, bridge::request_ack, id);
    rig.core.tick(11);
    require(rig.sent.size() == 2);
    rig.core.tick(12);
    rig.core.radio_complete(true);
    rig.core.tick(21);
    require(rig.sent.size() == 3);
    rig.core.tick(22);
    rig.core.radio_complete(true);
    rig.core.tick(32);
    rig.core.tick(100);
    require(rig.sent == std::vector<Bytes>({rig.first, rig.second, rig.second, rig.second}));
    rig.status(0);
}

void retry_receiver_acks_only_accepted_samples_and_suppresses_duplicates()
{
    Rig rig;
    auto wire = bridge::radio_frame(0, bridge::acknowledged_topic_code, rig.first, Bytes(17, 125));
    rig.serial_accepted = false;
    rig.core.receive(rig.first, wire);
    rig.core.tick(1);
    require(rig.functions.empty() && rig.replies.empty());
    rig.serial_accepted = true;
    for (unsigned now : {10, 20}) {
        rig.core.receive(rig.first, wire);
        rig.core.tick(now);
        rig.core.radio_complete(true);
    }
    require(rig.replies.size() == 1);
    require(rig.functions == std::vector<uint16_t>({bridge::topic_ack, bridge::topic_ack}));
}

void delayed_ack_cancels_a_queued_retry()
{
    Rig rig;
    const Bytes id(8, 19);
    Bytes payload = id;
    payload.insert(payload.end(), 8, 125);
    rig.core.usb(rig.batch(bridge::radio_frame(0, bridge::acknowledged_topic_code, rig.local, payload)));
    rig.core.tick(1);
    rig.core.radio_complete(true);
    rig.core.tick(2);
    rig.core.tick(11);
    rig.core.receive(rig.first, bridge::radio_frame(0, bridge::topic_ack, rig.first, id));
    rig.core.tick(12);
    rig.core.radio_complete(true);
    rig.core.receive(rig.second, bridge::radio_frame(0, bridge::topic_ack, rig.second, id));
    rig.core.tick(13);
    require(rig.sent == std::vector<Bytes>({rig.first, rig.second}));
    rig.status(0);
}

void finite_topic_lifetime_stops_retries_at_expiry()
{
    Rig rig;
    rig.core.usb(command(5, bridge::peers_property, rig.second));
    rig.replies.clear();
    auto wire = bridge::radio_frame(0, bridge::acknowledged_topic_code, rig.local, Bytes(16, 125));
    auto request = rig.batch(wire);
    request.push_back(0);
    bridge::number(request, 5, 4);
    rig.core.usb(request);
    rig.status(3);
    rig.replies.clear();
    request[request.size() - 5] = 2;
    rig.core.usb(request);
    rig.core.tick(1);
    rig.core.radio_complete(true);
    rig.core.tick(2);
    require(rig.sent.size() == 1);
    rig.core.tick(3);
    rig.core.radio_complete(true);
    rig.core.tick(5);
    rig.core.tick(50);
    require(rig.sent == std::vector<Bytes>({rig.first, rig.first}));
    rig.status(0);
}

Bytes topic_sample(const Bytes &source, uint8_t id, uint8_t hashes = 125)
{
    Bytes payload(8, id);
    payload.insert(payload.end(), 8, hashes);
    return bridge::radio_frame(0, bridge::acknowledged_topic_code, source, payload);
}

void new_sample_cancels_queued_retries_for_all_destinations()
{
    Rig rig;
    rig.core.usb(rig.batch(topic_sample(rig.local, 1)));
    for (auto now : {1, 2}) {
        rig.core.tick(now);
        rig.core.radio_complete(true);
    }
    rig.core.usb(command(3, bridge::advertise_property, {1, 1, 0, 0}));
    rig.core.tick(3);
    require(rig.functions.back() == bridge::advertisement_code);
    rig.core.tick(12);
    rig.core.usb(rig.batch(topic_sample(rig.local, 2)));
    rig.core.radio_complete(true);
    for (auto now : {13, 14, 15, 16}) {
        rig.core.tick(now);
        rig.core.radio_complete(true);
    }
    require(rig.topic_ids == Bytes({1, 1, 2, 2}));
}

void late_ack_for_replaced_sample_preserves_new_retries()
{
    Rig rig;
    rig.core.usb(rig.batch(topic_sample(rig.local, 1)));
    for (auto now : {1, 2}) {
        rig.core.tick(now);
        rig.core.radio_complete(true);
    }
    rig.core.receive(rig.first, bridge::radio_frame(0, bridge::topic_ack, rig.first, Bytes(8, 1)));
    rig.core.usb(rig.batch(topic_sample(rig.local, 2)));
    for (auto now : {3, 4}) {
        rig.core.tick(now);
        rig.core.radio_complete(true);
    }
    rig.core.receive(rig.second, bridge::radio_frame(0, bridge::topic_ack, rig.second, Bytes(8, 1)));
    rig.core.receive(rig.first, bridge::radio_frame(0, bridge::topic_ack, rig.first, Bytes(8, 2)));
    rig.core.tick(14);
    require(rig.topic_ids == Bytes({1, 1, 2, 2, 2}));
    require(rig.sent.back() == rig.second);
}

void inflight_retry_completion_cannot_rearm_a_replaced_sample()
{
    Rig rig;
    rig.core.usb(command(5, bridge::peers_property, rig.second));
    rig.core.usb(rig.batch(topic_sample(rig.local, 1)));
    rig.core.tick(1);
    rig.core.radio_complete(true);
    rig.core.tick(11);
    rig.core.usb(rig.batch(topic_sample(rig.local, 2)));
    rig.core.radio_complete(true);
    rig.core.tick(12);
    rig.core.radio_complete(true);
    rig.core.receive(rig.first, bridge::radio_frame(0, bridge::topic_ack, rig.first, Bytes(8, 2)));
    rig.core.tick(22);
    require(rig.topic_ids == Bytes({1, 1, 2}));
}

void different_topic_preserves_retries()
{
    Rig rig;
    rig.core.usb(rig.batch(topic_sample(rig.local, 1)));
    for (auto now : {1, 2}) {
        rig.core.tick(now);
        rig.core.radio_complete(true);
    }
    auto wire = topic_sample(rig.local, 2, 42);
    auto value = rig.first;
    bridge::number(value, wire.size(), 2);
    value.insert(value.end(), wire.begin(), wire.end());
    rig.core.usb(command(3, bridge::stream_property, value));
    for (auto now : {3, 11, 12}) {
        rig.core.tick(now);
        rig.core.radio_complete(true);
    }
    require(rig.topic_ids == Bytes({1, 1, 2, 1, 1}));
}

void topic_window_handles_bursts_delayed_retries_and_new_sessions()
{
    Rig rig;
    auto receive = [&](uint32_t sequence, uint32_t session = 1, uint64_t hashes = 125) {
        Bytes payload;
        bridge::number(payload, session, 4, true);
        bridge::number(payload, sequence, 4, true);
        bridge::number(payload, hashes, 8, true);
        rig.core.receive(rig.first,
            bridge::radio_frame(0, bridge::acknowledged_topic_code, rig.first, payload));
    };
    for (unsigned sequence = 1; sequence <= 1000; ++sequence) {
        receive(sequence);
        rig.core.tick(1);
        rig.core.radio_complete(true);
    }
    require(rig.replies.size() == 1000);
    rig.core.update_time(750);
    receive(1);
    receive(1000);
    require(rig.replies.size() == 1000);
    receive(1002);
    receive(1001);
    receive(1001);
    receive(1, 2);
    receive(1, 1, 126);
    require(rig.replies.size() == 1004);
}

Bytes feedback(const Bytes &source, uint8_t id, uint8_t goal)
{
    Bytes payload(8, id);
    payload.insert(payload.end(), 8, 125);
    payload.insert(payload.end(), {0, 1, 0, 0});
    payload.insert(payload.end(), 16, goal);
    payload.push_back(42);
    return bridge::radio_frame(0, bridge::acknowledged_feedback_code, source, payload);
}

void each_attempt_waits_for_completion_before_starting_its_ack_timer()
{
    Rig rig;
    rig.core.usb(rig.batch(feedback(rig.local, 1, 7), 1));
    rig.core.tick(0);
    unsigned attempts = 0;
    for (unsigned completion : {30u, 80u, 130u}) {
        rig.core.tick(completion - 20);
        rig.core.tick(completion + 2);
        rig.core.radio_complete(true, completion);
        require(rig.core.next_deadline() == completion + 10);
        rig.core.tick(completion + 9);
        require(rig.sent.size() == ++attempts);
        rig.core.tick(completion + 10);
    }
    require(rig.topic_ids == Bytes({1, 1, 1}));
    rig.status(0);
}

void an_early_ack_cannot_be_rearmed_by_completion()
{
    Rig rig;
    rig.core.usb(rig.batch(feedback(rig.local, 1, 7), 1));
    rig.core.tick(0);
    rig.core.receive(rig.first, bridge::radio_frame(0, bridge::topic_ack, rig.first, Bytes(8, 1)));
    rig.core.tick(30);
    rig.core.radio_complete(true);
    rig.core.tick(40);
    require(rig.topic_ids == Bytes{1});
    rig.status(0);
}

void a_queued_retry_still_expires_after_one_interval()
{
    Rig rig;
    rig.core.usb(rig.batch(topic_sample(rig.local, 1)));
    rig.core.tick(0);
    rig.core.radio_complete(true);
    rig.core.tick(1);  // Second destination occupies the radio.
    rig.core.tick(10);
    rig.core.tick(20);
    rig.core.receive(rig.second, bridge::radio_frame(0, bridge::topic_ack, rig.second, Bytes(8, 1)));
    rig.core.radio_complete(true);
    rig.core.tick(21);
    rig.core.tick(31);
    require(rig.sent == std::vector<Bytes>({rig.first, rig.second}));
    rig.status(0);
}

void feedback_retries_are_per_goal()
{
    Rig rig;
    rig.core.usb(rig.batch(feedback(rig.local, 1, 7), 1));
    rig.core.tick(1);
    rig.core.radio_complete(true);
    rig.core.usb(rig.batch(feedback(rig.local, 2, 8), 2));
    rig.core.tick(2);
    rig.core.radio_complete(true);
    rig.core.receive(rig.second, bridge::radio_frame(0, bridge::topic_ack, rig.second, Bytes(8, 1)));
    rig.core.receive(rig.second, bridge::radio_frame(0, bridge::topic_ack, rig.second, Bytes(8, 2)));
    rig.core.tick(10);
    require(rig.sent == std::vector<Bytes>({rig.first, rig.second}));
    for (auto now : {11, 21, 31, 50}) {
        rig.core.tick(now);
        rig.core.radio_complete(true);
    }
    require(rig.sent == std::vector<Bytes>({rig.first, rig.second, rig.first, rig.first}));
    require(rig.topic_ids == Bytes({1, 2, 1, 1}));
}

void feedback_requires_a_live_goal_route()
{
    Rig rig;
    auto wire = feedback(rig.local, 1, 7);
    rig.core.usb(rig.batch(wire));
    rig.status(3);
    rig.replies.clear();
    rig.core.usb(rig.batch(wire, 99));
    rig.status(13);
    rig.replies.clear();
    auto short_frame = bridge::radio_frame(0, bridge::acknowledged_feedback_code, rig.local, Bytes(35));
    rig.core.usb(rig.batch(short_frame, 1));
    rig.status(3);
    rig.core.tick(1);
    require(rig.sent.empty());
}

void feedback_ack_requires_admission_and_deduplicates_per_goal()
{
    Rig rig;
    auto first = feedback(rig.first, 1, 7);
    rig.serial_accepted = false;
    rig.core.receive(rig.first, first);
    rig.core.tick(1);
    require(rig.sent.empty());
    rig.serial_accepted = true;
    for (const auto &wire : {first, first, feedback(rig.first, 1, 8), topic_sample(rig.first, 1)}) {
        rig.core.receive(rig.first, wire);
        rig.core.tick(2);
        rig.core.radio_complete(true);
    }
    require(rig.replies.size() == 3);
    require(rig.functions == std::vector<uint16_t>(4, bridge::topic_ack));
}

void feedback_supersession_and_expiry()
{
    Rig rig;
    rig.core.usb(rig.batch(feedback(rig.local, 1, 7), 1));
    rig.core.tick(1);
    rig.core.radio_complete(true);
    auto next = rig.batch(feedback(rig.local, 2, 7), 1);
    next.push_back(2);
    bridge::number(next, 6, 4);
    rig.core.usb(next);
    for (auto now : {2, 3, 5, 7, 11, 21}) {
        rig.core.tick(now);
        rig.core.radio_complete(true);
    }
    require(rig.topic_ids == Bytes({1, 2, 2}));
}

struct ExchangeRig : Rig {
    const Bytes id{0,1,2,3,4,5,6,7};
    void submit(uint16_t code)
    {
        const auto wire = bridge::radio_frame(0, code, local, id);
        auto value = first;
        bridge::number(value, wire.size(), 2);
        value.insert(value.end(), wire.begin(), wire.end());
        core.usb(command(3, bridge::stream_property, value));
    }
    void ack(uint16_t code)
    { core.receive(first, bridge::radio_frame(0, code, first, id)); }
};

void initial_exchange_waits_for_dispatch()
{
    ExchangeRig rig;
    rig.submit(bridge::topic_code);
    rig.core.tick(0);
    rig.submit(bridge::service_request);
    rig.ack(bridge::request_ack);  // No attempt has been handed to the radio.
    rig.submit(bridge::service_request);
    rig.status(12);
    rig.core.tick(400);
    rig.core.radio_complete(true);
    rig.core.tick(401);
    rig.core.radio_complete(true);
    rig.core.tick(500);
    require(rig.sent.size() == 2);
    rig.core.tick(501);
    require(rig.sent.size() == 3);
}

void exchange_timers_start_on_each_completion()
{
    ExchangeRig rig;
    rig.submit(bridge::service_request);
    rig.core.tick(0);
    unsigned attempts = 0;
    for (unsigned completion : {400u, 700u, 900u, 1100u}) {
        rig.core.tick(completion - 100);
        rig.core.tick(completion + 2);
        rig.core.radio_complete(true, completion);
        require(rig.core.next_deadline() == completion + 100);
        rig.core.tick(completion + 99);
        require(rig.sent.size() == ++attempts);
        rig.status(0);
        rig.core.tick(completion + 100);
    }
    require(rig.replies.size() == 2 && rig.sent.size() == 4);
    rig.core.tick(1300);
    require(rig.replies.size() == 2 && rig.sent.size() == 4);
}

void matching_ack_cancels_queued_exchange_retries()
{
    for (auto code : {bridge::service_request, bridge::service_response,
                      bridge::send_goal_request, bridge::send_goal_response,
                      bridge::cancel_goal_request, bridge::cancel_goal_response,
                      bridge::get_result_request, bridge::get_result_response}) {
        ExchangeRig rig;
        rig.submit(code);
        rig.core.tick(0);
        rig.core.radio_complete(true);
        rig.submit(bridge::topic_code);
        rig.core.tick(1);
        rig.core.tick(100);
        rig.ack(bridge::response_code(code) ? bridge::response_ack : bridge::request_ack);
        rig.core.radio_complete(true);
        rig.core.tick(101);
        rig.core.tick(500);
        require(rig.functions == std::vector<uint16_t>({code, bridge::topic_code}));
        require(rig.replies.size() == 2);
    }
}

void ack_during_exchange_cannot_rearm_retries()
{
    ExchangeRig rig;
    rig.submit(bridge::get_result_response);
    rig.core.tick(0);
    rig.core.tick(150);
    rig.ack(bridge::response_ack);
    rig.core.radio_complete(true);
    rig.core.tick(250);
    require(rig.sent.size() == 1);
    rig.status(0);
}

void expired_exchange_retry_is_never_dispatched()
{
    ExchangeRig rig;
    rig.submit(bridge::service_request);
    rig.core.tick(0);
    rig.core.radio_complete(true);
    rig.submit(bridge::topic_code);
    rig.core.tick(1);
    rig.core.tick(100);
    rig.core.tick(200);
    rig.core.radio_complete(true);
    rig.core.tick(201);
    rig.core.tick(500);
    require(rig.sent.size() == 2 && rig.replies.size() == 3);
}

void exchange_retries_stop_before_duplicate_retention_ends()
{
    ExchangeRig rig;
    rig.submit(bridge::send_goal_request);
    rig.core.tick(0);
    for (unsigned now : {600u, 1300u, 2000u}) {
        rig.core.tick(now);
        rig.core.radio_complete(true);
        rig.core.tick(now + 100);
    }
    require(rig.sent.size() == 3 && rig.replies.size() == 2);
}

int main()
{
    initial_exchange_waits_for_dispatch();
    exchange_timers_start_on_each_completion();
    matching_ack_cancels_queued_exchange_retries();
    ack_during_exchange_cannot_rearm_retries();
    expired_exchange_retry_is_never_dispatched();
    exchange_retries_stop_before_duplicate_retention_ends();
    each_attempt_waits_for_completion_before_starting_its_ack_timer();
    an_early_ack_cannot_be_rearmed_by_completion();
    a_queued_retry_still_expires_after_one_interval();
    feedback_retries_are_per_goal();
    feedback_requires_a_live_goal_route();
    feedback_ack_requires_admission_and_deduplicates_per_goal();
    feedback_supersession_and_expiry();
    shared_frame_and_single_completion();
    submission_failure_does_not_stall_batch();
    malformed_batches_are_atomic();
    capacity_is_per_destination_and_atomic();
    expiry_preserves_newer_batches_and_inflight_storage();
    maximum_batch_fits_one_usb_frame();
    advertisements_and_acks_keep_priority();
    retry_only_the_unacknowledged_destination();
    retry_receiver_acks_only_accepted_samples_and_suppresses_duplicates();
    delayed_ack_cancels_a_queued_retry();
    finite_topic_lifetime_stops_retries_at_expiry();
    new_sample_cancels_queued_retries_for_all_destinations();
    late_ack_for_replaced_sample_preserves_new_retries();
    inflight_retry_completion_cannot_rearm_a_replaced_sample();
    different_topic_preserves_retries();
    topic_window_handles_bursts_delayed_retries_and_new_sessions();
}
