#include "../../esp_now/common/network_core.hpp"
#include "../../esp_now/common/status_led.hpp"
#include <stdexcept>

void require(bool value)
{
    if (!value) throw std::runtime_error("Spinel codec check failed");
}

bridge::Bytes command(uint32_t code, uint32_t property, const bridge::Bytes &value)
{
    bridge::Bytes message{0x81};
    bridge::packed(message, code);
    bridge::packed(message, property);
    message.insert(message.end(), value.begin(), value.end());
    return message;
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

void asynchronous_completion()
{
    bridge::Bytes local{2,0,0,0,0,1}, peer{2,0,0,0,0,2}, response;
    unsigned calls = 0;
    bridge::NetworkCore core(local, [&](const auto &, const auto &) { ++calls; return true; },
        [&](const auto &value) { response = value; return true; }, true, 19);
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
    for (unsigned id = 0; id < 104; ++id) receive(id);
    require(forwarded == 103 && acks == 103);
    receive(0, 1999);
    require(forwarded == 103 && acks == 104);
    receive(103, 1999);
    require(forwarded == 103 && acks == 104);
    receive(103, 2000);
    require(forwarded == 104 && acks == 105);
    receive(103, 2000);
    require(forwarded == 104 && acks == 106);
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
    idle_deadlines();
    retry_deadline_after_idle();
    duplicate_cache_admission();
    activity_led();
    asynchronous_completion();
    queued_host_send_has_a_deadline();
    hardware_control_failure();
    scheduling();
    rejected_request_is_never_retried();
    bridge::Bytes check{'1','2','3','4','5','6','7','8','9'};
    require(bridge::crc(check) == 0x29b1);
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
