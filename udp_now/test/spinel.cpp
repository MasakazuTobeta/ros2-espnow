#include "../../esp_now/common/spinel_application.hpp"
#include "../../esp_now/common/status_led.hpp"
#include <stdexcept>

void require(bool value, const char *message = "Spinel codec check failed")
{
    if (!value) throw std::runtime_error(message);
}

bridge::Bytes command(uint32_t code, uint32_t property, const bridge::Bytes &value)
{
    bridge::Bytes message{0x81};
    bridge::packed(message, code);
    bridge::packed(message, property);
    message.insert(message.end(), value.begin(), value.end());
    return message;
}

void radio_payload_borrows_the_frame()
{
    const bridge::Bytes mac{2,0,0,0,0,1};
    const bridge::Bytes first{0x7e, 0x7d}, second{0xf8, 0x13, 0x11};
    bridge::Bytes joined = first;
    joined.insert(joined.end(), second.begin(), second.end());
    require(bridge::hdlc(bridge::bytes_view(first), bridge::bytes_view(second)) == bridge::hdlc(joined));

    bridge::Bytes with_prefix{0x81};
    bridge::append_radio_frame(with_prefix, 123, bridge::topic_code, mac,
                               bridge::bytes_view(first), bridge::bytes_view(second));
    const auto wire = bridge::bytes_view(with_prefix).substr(1);
    const auto frame = bridge::parse_radio(wire);
    require(frame.payload.data() == wire.data() + bridge::radio_envelope_size - 2);
    require(frame.payload == bridge::bytes_view(joined));
}

void application_steps_service_fragmented_serial()
{
    const bridge::Bytes mac{2,0,0,0,0,1};
    bridge::SpinelApplication application(mac, [](const auto &, const auto &) { return false; },
                                          false, bridge::native_peer_capacity);
    const auto request = bridge::hdlc(command(2, bridge::info_property, {}));
    size_t offset = 0;
    unsigned polls = 0;
    bridge::HdlcDecoder decoder;
    bridge::Bytes reply;
    auto read = [&](uint8_t *data, size_t) {
        if (offset == request.size()) return 0;
        *data = request[offset++];
        return 1;
    };
    auto write = [&](const uint8_t *data, size_t size) {
        size = std::min(size, size_t(2));
        for (size_t i = 0; i < size; ++i)
            decoder.accept(data[i], [&](const auto &frame) { reply = frame; });
        return size;
    };
    auto step = [&] {
        return application.step([] { return uint64_t(10); }, read,
                                [&](auto &) { ++polls; }, write);
    };
    require(!step() && offset == 4 && polls == 1 && reply.empty());
    for (unsigned turn = 0; turn < 32 && reply.empty(); ++turn) step();
    require(!application.has_output() && !reply.empty());
    bridge::Reader info(reply);
    require(info.number(1) == 0x81 && bridge::unpack(info) == 6 &&
            bridge::unpack(info) == bridge::info_property);
    require(info.number(2) == 1 && info.take(6) == mac);
    require(info.number(2) == bridge::radio_frame_limit &&
            info.number(2) == bridge::native_peer_capacity);
}

void scheduling()
{
    bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2};
    std::vector<uint16_t> sent;
    bridge::NetworkCore core(local,
        [&](const auto &, const auto &wire) {
            sent.push_back(bridge::parse_radio(wire).function);
            return true;
        }, [](const auto &) { return true; });
    core.usb(command(4, bridge::peers_property, peer));
    bridge::Bytes configuration{1,3,123,0};
    core.usb(command(3, bridge::advertise_property, configuration));
    for (unsigned i = 0; i < 7; ++i) {
        bridge::Bytes body(16);
        body[7] = i;
        auto wire = bridge::radio_frame(123, i == 6 ? 0x201 : 0x301, local, body);
        auto value = peer;
        bridge::number(value, wire.size(), 2);
        value.insert(value.end(), wire.begin(), wire.end());
        core.usb(command(3, bridge::stream_property, value));
    }
    core.receive(peer, bridge::radio_frame(123, 0x301, peer, bridge::Bytes(16)));
    for (unsigned now = 1; now <= 7; ++now) core.tick(now);
    require(sent == std::vector<uint16_t>({0x101,0x501,0x301,0x301,0x301,0x301,0x201}));
}

void rejected_request_is_never_retried()
{
    bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2};
    unsigned requests = 0;
    bridge::Bytes response;
    bridge::NetworkCore core(local, [&](const auto &, const auto &wire) {
        if (bridge::parse_radio(wire).function == 0x301) ++requests;
        return true;
    }, [&](const auto &reply) { response = reply; return true; });
    core.usb(command(4, bridge::peers_property, peer));
    auto submit = [&](uint16_t code) {
        auto wire = bridge::radio_frame(0, code, local, bridge::Bytes(16));
        auto value = peer;
        bridge::number(value, wire.size(), 2);
        value.insert(value.end(), wire.begin(), wire.end());
        core.usb(command(3, bridge::stream_property, value));
    };
    for (unsigned i = 0; i < 50; ++i) submit(0x201);
    submit(0x301);
    require(response == bridge::Bytes({0x81,6,0,12}));
    for (unsigned now = 1; now <= 500; ++now) core.tick(now);
    require(requests == 0);
}

void temporary_key_is_write_only()
{
    using namespace bridge;
    Bytes peer{2,0,0,0,0,2}, response;
    NetworkCore core({2,0,0,0,0,1}, [](const auto &, const auto &) { return true; },
                     [&](const auto &value) { response = value; return true; }, true);
    const Bytes key(32, 0x7e);
    const auto update = command(3, fleet_key_property, key);
    const auto query = command(2, fleet_key_property, {});
    core.usb(update);
    require(response == command(6, 0, {2}));
    unsigned updates = 0;
    core.set_fleet_key = [&](ByteView value) { ++updates; return value == bytes_view(key); };
    core.usb(query);
    require(response == command(6, fleet_key_property, {0}));
    for (auto size : {0, 31, 33}) {
        core.usb(command(3, fleet_key_property, Bytes(size)));
        require(response == command(6, 0, {3}) && !updates);
    }
    core.usb(command(4, peers_property, peer));
    core.change_peer = [](const auto &, bool) { return false; };
    core.usb(update);
    require(response == command(6, 0, {1}) && !updates);
    core.change_peer = [](const auto &, bool) { return true; };
    core.usb(update);
    require(response == command(6, 0, {0}) && updates == 1);
    core.usb(command(2, peers_property, {}));
    require(response == command(6, peers_property, {}));
    core.usb(query);
    require(response == command(6, fleet_key_property, {1}));
}

void asynchronous_completion()
{
    bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2}, response;
    unsigned calls = 0;
    bridge::NetworkCore core(local, [&](const auto &, const auto &) { ++calls; return true; },
        [&](const auto &value) { response = value; return true; }, true, bridge::native_peer_capacity);
    core.usb(command(4, bridge::peers_property, peer));
    auto wire = bridge::radio_frame(0, 0x201, local, bridge::Bytes(8));
    auto value = peer;
    bridge::number(value, wire.size(), 2);
    value.insert(value.end(), wire.begin(), wire.end());
    core.usb(command(3, bridge::stream_property, value));
    response.clear();
    core.tick(1);
    core.tick(2);
    require(calls == 1 && response.empty());
    core.set_fleet_key = [](bridge::ByteView) -> bool { throw std::runtime_error("Rekey during TX"); };
    core.usb(command(3, bridge::fleet_key_property, bridge::Bytes(32)));
    require(response == command(6, 0, {12}));
    core.radio_complete(false);
    require(response == bridge::Bytes({0x81,6,0,1}));
    core.radio_complete(true);
    require(response == bridge::Bytes({0x81,6,0,1}));
    core.usb(command(3, bridge::stream_property, value));
    response.clear();
    core.tick(3);
    require(calls == 2 && response.empty());
    core.radio_complete(true);
    require(response == bridge::Bytes({0x81,6,0,0}));
}

void queued_host_send_has_a_deadline()
{
    bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2};
    unsigned requests = 0;
    std::vector<bridge::Bytes> replies;
    bridge::NetworkCore core(local, [&](const auto &, const auto &wire) {
        if (bridge::parse_radio(wire).function == 0x301) ++requests;
        return true;
    }, [&](const auto &value) {
        if (value[0] == 0x82) replies.push_back(value);
        return true;
    }, true);
    core.usb(command(4, bridge::peers_property, peer));
    auto wire = bridge::radio_frame(0, 0x301, local, bridge::Bytes(16));
    auto value = peer;
    bridge::number(value, wire.size(), 2);
    value.insert(value.end(), wire.begin(), wire.end());
    auto request = command(3, bridge::stream_property, value);
    request[0] = 0x82;
    core.usb(request);
    for (unsigned now = 1; now <= 500; ++now) {
        core.receive(peer, bridge::radio_frame(0, 0x301, peer, bridge::Bytes(16)));
        core.tick(now);
        core.radio_complete(true);
    }
    require(replies == std::vector<bridge::Bytes>({{0x82, 6, 0, 12}}));
    for (unsigned now = 501; now <= 2500; ++now) {
        core.tick(now);
        core.radio_complete(true);
    }
    require(requests == 0 && replies.size() == 1);
}

void hardware_control_failure()
{
    bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2}, response;
    bridge::NetworkCore core(local, [](const auto &, const auto &) { return true; },
        [&](const auto &value) { response = value; return true; });
    core.change_peer = [](const auto &, bool) { return false; };
    core.usb(command(4, bridge::peers_property, peer));
    require(response == bridge::Bytes({0x81,6,0,1}));
    core.usb(command(2, bridge::peers_property, {}));
    require(response.size() == 5);
    core.set_channel = [](uint8_t) { return false; };
    core.usb(command(3, bridge::advertise_property, {1,3,123,0}));
    require(response == bridge::Bytes({0x81,6,0,1}));
    core.usb(command(2, bridge::advertise_property, {}));
    require(bridge::Bytes(response.end()-4, response.end()) == bridge::Bytes({0,1,0,0}));
}

void idle_deadlines()
{
    bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2};
    unsigned sends = 0;
    bridge::NetworkCore core(local, [&](const auto &, const auto &) { ++sends; return true; },
        [](const auto &) { return true; }, true);
    require(core.next_deadline() == UINT64_MAX);
    core.update_time(5000);
    core.usb(command(3, bridge::advertise_property, {1,1,0,0}));
    require(core.next_deadline() == 5000);
    core.tick(5000);
    require(sends == 1 && core.next_deadline() == 6000);
    core.tick(5999);
    require(sends == 1);
    core.radio_complete(true);
    core.tick(6000);
    require(sends == 2);
    core.radio_complete(true);
    core.usb(command(3, bridge::advertise_property, {0,1,0,0}));
    require(core.next_deadline() == UINT64_MAX);
    core.update_time(9000);
    core.receive(peer, bridge::radio_frame(0, 0x301, peer, bridge::Bytes(16)));
    require(core.next_deadline() == 9000);
    core.tick(9000);
    require(core.next_deadline() == 11000);
    core.radio_complete(true);
    core.update_time(11000);
    require(core.next_deadline() == 14000);
    core.update_time(14000);
    require(core.next_deadline() == UINT64_MAX);
}

void retry_deadline_after_idle()
{
    bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2};
    unsigned sends = 0;
    bridge::NetworkCore core(local, [&](const auto &, const auto &) { ++sends; return true; },
        [](const auto &) { return true; });
    core.usb(command(4, bridge::peers_property, peer));
    core.update_time(9000);
    auto wire = bridge::radio_frame(0, 0x301, local, bridge::Bytes(16));
    auto value = peer;
    bridge::number(value, wire.size(), 2);
    value.insert(value.end(), wire.begin(), wire.end());
    core.usb(command(3, bridge::stream_property, value));
    core.tick(9000);
    require(sends == 1 && core.next_deadline() == 9100);
    core.tick(9099);
    require(sends == 1);
    core.tick(9100);
    require(sends == 2 && core.next_deadline() == 9200);
}

void mixed_rpc_receipts()
{
    const bridge::Bytes local{2,0,0,0,0,1}, a{2,0,0,0,0,2}, b{2,0,0,0,0,3};
    unsigned forwarded = 0, acks = 0;
    bool serial_ready = true;
    bridge::NetworkCore core(local, [&](const auto &, const auto &) { ++acks; return true; },
        [&](const auto &) { if (!serial_ready) return false; ++forwarded; return true; });
    auto receive = [&](uint64_t id, const auto &source, uint16_t function, uint64_t now = 0) {
        core.update_time(now);
        bridge::Bytes payload;
        bridge::number(payload, id, 8, true);
        core.receive(source, bridge::radio_frame(0, function, source, payload));
        core.tick(now);
    };
    const auto request = bridge::service_request;
    const uint16_t operations[] = {request, bridge::send_goal_request,
                                   bridge::cancel_goal_request, bridge::get_result_request};
    for (unsigned id = 1; id < 1500; ++id) receive(id, a, operations[id % 4]);
    require(forwarded == 1499 && acks == 1499);
    receive(63, a, bridge::get_result_request, 500);
    receive(64, a, request, 501);
    require(forwarded == 1499 && acks == 1501);
    serial_ready = false;
    receive(0, a, request, 502);
    require(forwarded == 1499 && acks == 1501);
    serial_ready = true;
    receive(0, a, request, 503);
    receive(0, b, request, 503);
    receive(0, a, bridge::service_response, 503);
    receive(1ULL << 32, a, request, 503);
    require(forwarded == 1503 && acks == 1505);
    receive(0, a, request, 2000);
    require(forwarded == 1503 && acks == 1506);
    receive(0, a, request, 2503);
    require(forwarded == 1504 && acks == 1507);
}

void duplicate_cache_admission()
{
    static_assert(bridge::duplicate_capacity == 128);
    bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2};
    unsigned forwarded = 0, acks = 0;
    bridge::NetworkCore core(local, [&](const auto &, const auto &) { ++acks; return true; },
        [&](const auto &) { ++forwarded; return true; });
    auto receive = [&](unsigned id, uint64_t now = 0) {
        core.update_time(now);
        bridge::Bytes payload;
        bridge::number(payload, id, 8, true);
        core.receive(peer, bridge::radio_frame(0, 0x301, peer, payload));
        core.tick(now);
    };
    for (unsigned id = 0; id < 104; ++id) receive(id * 64);
    require(forwarded == 103 && acks == 103);
    receive(0, 1999);
    require(forwarded == 103 && acks == 104);
    receive(103 * 64, 1999);
    require(forwarded == 103 && acks == 104);
    receive(1, 1999);  // An unseen ID fits in an existing block.
    require(forwarded == 104 && acks == 105);
    receive(103 * 64, 2000);
    require(forwarded == 105 && acks == 106);
    receive(103 * 64, 2000);
    require(forwarded == 105 && acks == 107);
}

void opposite_directions_with_the_same_id_retry_independently()
{
    using namespace bridge;
    const Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2}, id{0,1,2,3,4,5,6,255};
    std::vector<uint16_t> sent;
    NetworkCore core(local, [&](const auto &, const auto &wire) {
        sent.push_back(parse_radio(wire).function);
        return true;
    }, [](const auto &) { return true; });
    core.usb(command(4, peers_property, peer));
    for (auto code : {service_request, service_response}) {
        auto wire = radio_frame(0, code, local, id);
        Bytes value = peer;
        number(value, wire.size(), 2);
        value.insert(value.end(), wire.begin(), wire.end());
        core.usb(command(3, stream_property, value));
        core.tick(0);
    }
    core.receive(peer, radio_frame(0, request_ack, peer, id));
    core.tick(100);
    core.tick(101);
    core.receive(peer, radio_frame(0, response_ack, peer, id));
    core.tick(201);
    require(sent == std::vector<uint16_t>{service_request, service_response, service_response});
}

void wrong_ack_leaves_exchange_bounded()
{
    const bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2}, other{2,0,0,0,0,3};
    const bridge::Bytes id(8, 1);
    unsigned sends = 0;
    const uint8_t *request_storage = nullptr;
    std::vector<bridge::Bytes> notifications;
    bridge::NetworkCore core(local, [&](const auto &, const auto &wire) {
        if (sends == 0) request_storage = wire.data();
        if (sends < 4) require(wire.data() == request_storage, "Retry copied the queued frame");
        ++sends;
        return true;
    },
        [&](const auto &message) {
            if (message.front() == 0x80) notifications.push_back(message);
            return true;
        });
    core.usb(command(4, bridge::peers_property, peer));
    auto send = [&](uint16_t code) {
        const auto wire = bridge::radio_frame(0, code, local, id);
        auto value = peer;
        bridge::number(value, wire.size(), 2);
        value.insert(value.end(), wire.begin(), wire.end());
        core.usb(command(3, bridge::stream_property, value));
    };
    send(bridge::service_request);
    core.tick(0);
    core.receive(other, bridge::radio_frame(0, bridge::request_ack, other, id));
    core.receive(peer, bridge::radio_frame(0, bridge::response_ack, peer, id));
    core.receive(peer, bridge::radio_frame(0, bridge::request_ack, peer, bridge::Bytes(8, 2)));
    for (unsigned now : {100, 200, 300, 400}) core.tick(now);
    require(sends == 4 && notifications.size() == 1);
    bridge::Reader event(notifications.front());
    require(event.number(1) == 0x80 && bridge::unpack(event) == 6);
    require(bridge::unpack(event) == bridge::timeout_property);
    require(event.take(6) == peer && event.take(8) == id && event.number(1) == 0);
    core.tick(800);
    require(sends == 4 && notifications.size() == 1);
    send(bridge::topic_code);
    core.tick(801);
    require(sends == 5);
}

void serial_backpressure_allows_a_reliable_retry()
{
    const bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2};
    bool serial_available = false;
    unsigned delivered = 0, acks = 0;
    bridge::NetworkCore core(local, [&](const auto &, const auto &wire) {
        require(bridge::parse_radio(wire).function == bridge::request_ack);
        ++acks;
        return true;
    }, [&](const auto &) {
        if (!serial_available) return false;
        ++delivered;
        return true;
    });
    const auto wire = bridge::radio_frame(0, bridge::send_goal_request, peer, bridge::Bytes(8, 1));
    core.receive(peer, wire);
    core.tick(0);
    require(acks == 0 && delivered == 0);
    serial_available = true;
    core.receive(peer, wire);
    core.tick(100);
    core.receive(peer, wire);
    core.tick(200);
    require(acks == 2 && delivered == 1);
}

void short_advertisement_bursts_preserve_progress(bool truncate)
{
    const bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2}, source{2,0,0,0,0,3};
    constexpr unsigned bursts = 4, inputs_per_burst = 256;
    unsigned delivered = 0, acknowledgments = 0;
    bridge::Bytes reply;
    bridge::NetworkCore core(local, [&](const auto &destination, const auto &wire) {
        require(destination == peer && bridge::parse_radio(wire).function == bridge::request_ack, "Unexpected send during short advertisement burst");
        ++acknowledgments;
        return true;
    }, [&](const auto &value) {
        if (value.front() == 0x80) ++delivered;
        else reply = value;
        return true;
    });
    auto short_frame = bridge::radio_frame(0, bridge::advertisement_code, source, {});
    if (truncate) short_frame.resize(short_frame.size() - 2);
    for (unsigned window = 0; window <= bursts; ++window) {
        if (window < bursts)
            for (unsigned i = 0; i < inputs_per_burst; ++i) core.receive(source, short_frame, bridge::Delivery::broadcast);
        const auto request = bridge::radio_frame(0, bridge::service_request, peer, bridge::Bytes(8, window));
        core.receive(peer, request);
        core.tick(window);
        require(delivered == window + 1 && acknowledgments == window + 1,
                "Valid request did not make progress after short advertisement burst");
        core.usb(command(2, bridge::info_property, {}));
        bridge::Reader info(reply);
        require(info.number(1) == 0x81 && bridge::unpack(info) == 6 &&
                bridge::unpack(info) == bridge::info_property, "Control query failed after short advertisement burst");
    }
    core.usb(command(2, bridge::stats_property, {}));
    bridge::Reader stats(reply);
    stats.number(1);
    require(bridge::unpack(stats) == 6 && bridge::unpack(stats) == bridge::stats_property, "Stats query failed after short advertisement burst");
    stats.take(21);  // All fields before RX drops, including TX drops.
    const auto drops = stats.number(4);
    if (drops != bursts * inputs_per_burst)
        throw std::runtime_error("Short advertisement drop count (" +
                                 std::string(truncate ? "truncated" : "empty") + "): " +
                                 std::to_string(drops));
    core.usb(command(2, bridge::peers_property, {}));
    bridge::Reader peers(reply);
    peers.number(1);
    require(bridge::unpack(peers) == 6 && bridge::unpack(peers) == bridge::peers_property, "Peer query failed after short advertisement burst");
    require(peers.take(peers.remaining()) == peer, "Unexpected peer list after short advertisement burst");
}

void activity_led()
{
    bridge::StatusLed led;
    require(led.next_deadline() == 500);
    require(!led.heartbeat_due(0) && !led.heartbeat_due(499));
    require(led.heartbeat_due(500));
    require(led.next_deadline() == 1000);
    require(!led.toggle());
    require(led.toggle());
    require(!led.toggle());
    require(!led.heartbeat_due(999) && led.heartbeat_due(1000));
    require(led.toggle());
    require(!led.heartbeat_due(1001));
}

int main()
{
    application_steps_service_fragmented_serial();
    radio_payload_borrows_the_frame();
    idle_deadlines();
    retry_deadline_after_idle();
    mixed_rpc_receipts();
    duplicate_cache_admission();
    opposite_directions_with_the_same_id_retry_independently();
    wrong_ack_leaves_exchange_bounded();
    serial_backpressure_allows_a_reliable_retry();
    short_advertisement_bursts_preserve_progress(true);
    short_advertisement_bursts_preserve_progress(false);
    activity_led();
    temporary_key_is_write_only();
    asynchronous_completion();
    queued_host_send_has_a_deadline();
    hardware_control_failure();
    scheduling();
    rejected_request_is_never_retried();
    bridge::Bytes check{'1','2','3','4','5','6','7','8','9'};
    require(bridge::crc(check) == 0x29b1);
    require(bridge::fcs(check) == 0x6f91);
    const auto view = bridge::bytes_view(check);
    for (std::size_t split = 0; split <= view.size(); ++split)
        require(bridge::fcs(view.substr(split), bridge::fcs(view.substr(0, split))) == 0x6f91);
    for (std::size_t size : {std::size_t(0), std::size_t(256), std::size_t(2000)}) {
        bridge::Bytes payload(size);
        for (std::size_t i = 0; i < size; ++i) payload[i] = i % 256;
        auto encoded = bridge::hdlc(payload);
        bridge::HdlcDecoder decoder;
        unsigned calls = 0;
        for (auto byte : encoded) decoder.accept(byte, [&](const auto &decoded) {
            require(decoded == payload);
            ++calls;
        });
        require(calls == 1);
        encoded[1] ^= 1;
        for (auto byte : encoded) decoder.accept(byte, [&](const auto &) {
            ++calls;
        });
        require(calls == 1);
    }
    bridge::Bytes mac{2, 0, 0, 0, 0, 1};
    auto wire = bridge::radio_frame(123, 0x301, mac, bridge::Bytes(8));
    require(bridge::parse_radio(wire).function == 0x301);
    wire.back() ^= 1;
    bool rejected = false;
    try { bridge::parse_radio(wire); }
    catch (const std::out_of_range &) { rejected = true; }
    require(rejected);
}
