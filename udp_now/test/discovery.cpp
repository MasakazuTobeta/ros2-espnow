#include "../../esp_now/common/network_core.hpp"
#include <cstdlib>
#include <stdexcept>

using bridge::Bytes;
void require(bool condition) { if (!condition) throw std::runtime_error("Discovery ownership regression"); }

Bytes command(unsigned operation, unsigned property, const Bytes &value = {})
{
    Bytes result{0x81};
    bridge::packed(result, operation);
    bridge::packed(result, property);
    result.insert(result.end(), value.begin(), value.end());
    return result;
}

struct Radio {
    Bytes local, wire, first{2,0,0,0,0,1}, second{2,0,0,0,0,2};
    std::vector<Bytes> serial, sent;
    std::vector<std::pair<Bytes, bool>> edits;
    bool reject_insert = false, reject_remove = false;
    bridge::NetworkCore core;
    explicit Radio(unsigned capacity = 20, uint8_t id = 9)
        : local{2,0,0,0,0,id},
          core(local, [&](const auto &mac, const auto &frame) {
                   wire = frame;
                   sent.push_back(mac);
                   return true;
               },
               [&](const auto &message) { serial.push_back(message); return true; }, false, capacity)
    {
        core.change_peer = [&](const auto &mac, bool insert) {
            edits.emplace_back(mac, insert);
            return insert ? !reject_insert : !reject_remove;
        };
    }
    void advertise(const Bytes &mac, const std::string &json, unsigned scope = 0)
    { core.receive(mac, bridge::radio_frame(scope, 0x101, mac, Bytes(json.begin(), json.end())), bridge::Delivery::broadcast); }
    Bytes get(unsigned property, const Bytes &query = {})
    {
        serial.clear();
        core.usb(command(2, property, query));
        bridge::Reader reader(serial.back());
        require(reader.number(1) == 0x81 && bridge::unpack(reader) == 6);
        require(bridge::unpack(reader) == property);
        return reader.take(reader.remaining());
    }
    Bytes routes(uint8_t kind, uint32_t name, uint32_t type)
    {
        Bytes query{kind};
        bridge::number(query, name, 4, true);
        bridge::number(query, type, 4, true);
        return get(bridge::routes_property, query);
    }
    void configure(unsigned lease, bool routed = true)
    {
        Bytes value;
        bridge::number(value, lease, 4);
        value.push_back(routed);
        core.usb(command(3, bridge::discovery_property, value));
    }
    void send(unsigned operation, uint32_t handle = 0)
    {
        Bytes body;
        if (operation != 0x201) body = Bytes(8, 42);
        bridge::number(body, 1, 4, true);
        bridge::number(body, 2, 4, true);
        body.resize(body.size() + 16);
        auto wire = bridge::radio_frame(0, operation, local, body);
        Bytes value;
        bridge::number(value, handle, 4);
        bridge::number(value, wire.size(), 2);
        value.insert(value.end(), wire.begin(), wire.end());
        serial.clear();
        core.usb(command(3, bridge::routed_property, value));
    }
};

const std::string topic = R"({"topics":[{"name_hash":"00000001","type_hash":"00000002"}]})";
const std::string other = R"({"topics":[{"name_hash":"00000003","type_hash":"00000004"}]})";
const std::string service = R"({"services":[{"name_hash":"00000001","type_hash":"00000002"}]})";

void outgoing_advertisements_preserve_format_and_retry_after_allocation_failure()
{
    const Bytes mac{2, 0, 0, 0, 0, 1};
    std::vector<Bytes> frames;
    bridge::NetworkCore core(mac,
        [&](const auto &destination, const auto &wire) {
            require(destination == bridge::broadcast);
            frames.push_back(wire);
            return true;
        }, [](const auto &) { return true; });
    Bytes configuration{1, 1, 0, 0};
    core.usb(command(3, bridge::advertise_property, configuration));
    core.tick(0);
    require(frames.size() == 1);
    auto empty = bridge::parse_radio(frames.back());
    require(std::string(empty.payload.begin(), empty.payload.end()) ==
            R"({"topics":[],"services":[],"actions":[]})");

    for (unsigned i = 0; i < 30; ++i) {
        configuration.push_back(i % 3);
        bridge::number(configuration, i, 4);
        bridge::number(configuration, UINT32_MAX, 4);
    }
    core.usb(command(3, bridge::advertise_property, configuration));
    core.tick(1);
    require(frames.size() == 2);
    auto first = bridge::parse_descriptors(bridge::parse_radio(frames.back()).payload);
    require(first.size() == 29 && first.count({1, 28, UINT32_MAX}) == 1);
    require(first.count({2, 29, UINT32_MAX}) == 0 && frames.back().size() == 1443);

    static unsigned allocations;
    allocations = 0;
    cJSON_Hooks hooks{[](std::size_t size) -> void * {
        return ++allocations == 18 ? nullptr : std::malloc(size);
    }, std::free};
    cJSON_InitHooks(&hooks);
    core.tick(1001);
    cJSON_InitHooks(nullptr);
    require(frames.size() == 2);

    core.tick(2001);
    require(frames.size() == 3);
    auto second = bridge::parse_descriptors(bridge::parse_radio(frames.back()).payload);
    require(second.size() == 29 && second.count({2, 29, UINT32_MAX}) == 1);
    require(second.count({1, 28, UINT32_MAX}) == 0 && frames.back().size() == 1443);
}

void discovery_bootstraps_without_linux_peer_edits()
{
    Radio radio;
    radio.advertise(radio.first, topic);
    radio.advertise(radio.second, topic);
    require(radio.edits == std::vector<std::pair<Bytes,bool>>({{radio.first,true}, {radio.second,true}}));
    auto routes = radio.routes(0, 1, 2);
    require(routes.size() == 29 && routes.front() == 2);
    auto edits = radio.edits;
    require(radio.routes(0, 1, 2) == routes && radio.edits == edits);
    radio.send(0x201);
    require(radio.serial.empty());
    radio.core.tick(1);
    radio.core.tick(2);
    require(radio.sent == std::vector<Bytes>({radio.first, radio.second}));
    require(radio.serial == std::vector<Bytes>{{0x81,6,0,0}});
}

void endpoint_lookup_preserves_mac_order_and_independent_expiry()
{
    bridge::Discovery routes;
    const bridge::Mac first{2,0,0,0,0,1}, second{2,0,0,0,0,2};
    const bridge::Endpoint key{0,1,2};
    routes.merge(second, {key}, 60);
    routes.merge(first, {{0,1,1}, key, {0,1,3}, {1,1,2}}, 50);
    routes.merge(first, {{0,1,3}}, 70);
    require(routes.destinations(key, 49) == bridge::Destinations{first, second});
    require(routes.destinations(key, 50) == bridge::Destinations{second});
    require(routes.destinations(key, 60).empty());
    require(routes.destinations({0,1,3}, 60) == bridge::Destinations{first});
    require(routes.destinations({0,1,0}, 0).empty());
    require(routes.destinations({2,1,2}, 0).empty());
    require(routes.deadline() == 50);
    routes.expire(50);
    require(routes.deadline() == 60);
    routes.merge(second, {key}, 80);
    require(routes.deadline() == 70);
    routes.forget(Bytes(first.begin(), first.end()));
    require(routes.deadline() == 80);
    routes.merge(second, {key}, 75);
    require(routes.deadline() == 75);
    routes.expire(75);
    require(routes.deadline() == UINT64_MAX);
}

void fragmented_advertisements_merge_with_independent_leases()
{
    Radio radio;
    radio.configure(50);
    radio.advertise(radio.first, topic);
    radio.core.update_time(20);
    radio.advertise(radio.first, other);
    radio.core.update_time(40);
    radio.advertise(radio.first, R"({"topics":[]})");
    radio.core.update_time(50);
    require(radio.routes(0, 1, 2) == Bytes{0});
    require(radio.routes(0, 3, 4).front() == 1);
    radio.core.update_time(70);
    require(radio.routes(0, 3, 4) == Bytes{0});
    require(radio.get(bridge::peers_property) == radio.first);
    radio.core.update_time(90);
    require(radio.get(bridge::peers_property).empty());
    require(radio.edits.back() == std::make_pair(radio.first, false));
}

void invalid_advertisements_cannot_register_or_refresh_peers()
{
    Radio radio;
    radio.advertise(radio.first, topic, 11);
    radio.advertise(radio.first, R"({"topics":[{"name_hash":"x","type_hash":"00000002"}]})");
    radio.advertise(radio.first, R"({"topics":1})");
    radio.advertise(radio.first, R"({"topics":[)");
    radio.advertise(radio.first, R"({"topics":[{"type_hash":"00000002"}]})");
    radio.advertise(radio.first, std::string(10, '[') + std::string(10, ']'));
    require(radio.edits.empty() && radio.serial.empty());
    radio.reject_insert = true;
    radio.advertise(radio.first, topic);
    require(radio.routes(0, 1, 2) == Bytes{0});
    radio.reject_insert = false;
    radio.advertise(radio.first, topic);
    require(radio.routes(0, 1, 2).front() == 1);
}

void peer_capacity_is_enforced_before_forwarding_discovery()
{
    Radio radio(1);
    radio.advertise(radio.first, topic);
    radio.serial.clear();
    radio.advertise(radio.second, topic);
    require(radio.serial.empty());
    require(radio.routes(0, 1, 2).front() == 1);
    radio.core.update_time(5000);
    radio.advertise(radio.second, topic);
    require(radio.routes(0, 1, 2).front() == 1);
    require(radio.get(bridge::peers_property) == radio.second);
}

void the_ncp_selects_only_a_unique_service_server()
{
    Radio radio;
    radio.advertise(radio.first, service);
    radio.send(0x301);
    require(radio.serial.size() == 1);
    bridge::Reader selected(radio.serial.front());
    require(selected.number(1) == 0x80 && bridge::unpack(selected) == 6);
    require(bridge::unpack(selected) == bridge::selected_property);
    require(selected.take(8) == Bytes(8, 42));
    require(selected.take(6) == radio.first && selected.number(4) != 0);
    require(selected.number(2) == 0x301 && !selected.remaining());
    radio.core.tick(1);
    require(radio.sent == std::vector<Bytes>{radio.first});
    radio.advertise(radio.second, service);
    radio.send(0x301);
    require(radio.serial == std::vector<Bytes>{{0x81,6,0,12}});
    radio.core.tick(2);
    require(radio.sent.size() == 1);
}

void old_handles_cannot_address_a_replaced_peer()
{
    Radio radio;
    radio.configure(50);
    radio.advertise(radio.first, topic);
    auto routes = radio.routes(0, 1, 2);
    bridge::Reader old(routes);
    old.take(7);
    auto handle = old.number(4);
    radio.core.update_time(50);
    radio.advertise(radio.first, topic);
    routes = radio.routes(0, 1, 2);
    bridge::Reader current(routes);
    current.take(7);
    auto replacement = current.number(4);
    require(handle != replacement);
    radio.send(0x302, handle);
    require(radio.serial == std::vector<Bytes>{{0x81,6,0,13}});
    radio.send(0x302, replacement);
    radio.core.tick(51);
    require(radio.sent == std::vector<Bytes>{radio.first});
}

void a_failed_peer_removal_has_bounded_retries()
{
    Radio radio;
    radio.configure(1);
    radio.advertise(radio.first, topic);
    radio.reject_remove = true;
    radio.core.update_time(1);
    require(radio.core.next_deadline() == 101);
    auto attempts = radio.edits.size();
    radio.core.update_time(50);
    require(radio.edits.size() == attempts);
    bool failed = false;
    try {
        for (unsigned now = 101; now <= 5001; now += 100) radio.core.update_time(now);
    } catch (const std::runtime_error &) { failed = true; }
    require(failed);
}

void route_purge_preserves_usb_encoding_and_relearns_fresh_context()
{
    Radio radio;
    radio.configure(5000);
    radio.advertise(radio.first, topic);
    auto old = radio.routes(0, 1, 2);
    radio.core.usb(command(3, bridge::routes_property));
    require(radio.get(bridge::discovery_property).back() == 1);
    require(radio.get(bridge::peers_property).empty());
    require(radio.routes(0, 1, 2) == Bytes{0});
    radio.advertise(radio.first, topic);
    auto current = radio.routes(0, 1, 2);
    require(current != old && current.front() == 1);
}

void invalid_delivery_has_no_side_effects()
{
    using bridge::Delivery;
    Radio radio;
    const auto &mac = radio.first;
    unsigned dropped = 0;
    auto reject = [&](uint16_t code, Delivery delivery, const Bytes &payload) {
        radio.core.receive(mac, bridge::radio_frame(0, code, mac, payload), delivery);
        ++dropped;
    };
    for (auto code : {0x201, 0x202, 0x301, 0x302, 0x401, 0x402, 0x403, 0x404, 0x405,
                      0x406, 0x410, 0x411, 0x412, 0x501, 0x502, 0x503, 0xffff})
        reject(code, Delivery::broadcast, Bytes(32));
    reject(bridge::advertisement_code, Delivery::unicast, Bytes(topic.begin(), topic.end()));
    reject(0xffff, Delivery::unicast, Bytes(32));
    radio.core.tick(1);
    require(radio.serial.empty() && radio.edits.empty() && radio.sent.empty());
    const auto stats = radio.get(bridge::stats_property);
    bridge::Reader counters(stats);
    counters.take_view(21);
    require(counters.number(4) == dropped);
    radio.advertise(mac, topic);
    require(radio.routes(0, 1, 2).front() == 1);
}

void enable_probes(Radio &radio)
{
    radio.core.probes.random = [seq = radio.local.back()](uint8_t *out, size_t size) mutable {
        std::fill_n(out, size, ++seq);
    };
    radio.core.probes.sign = [](bridge::ByteView, uint8_t *tag) {
        std::fill_n(tag, 16, 42);
        return true;
    };
    radio.core.usb(command(3, bridge::advertise_property, {1,1,0,0}));
}

void only_fresh_proofs_change_or_renew_the_verdict()
{
    Radio a, b(17, 1);
    enable_probes(a);
    enable_probes(b);
    auto accept = [](Radio &to, const Radio &from) {
        to.core.receive(from.local, from.wire, bridge::Delivery::broadcast);
    };
    auto verdict = [&](Radio &radio) { return radio.get(bridge::peer_state_property).at(7); };
    a.core.tick(0);
    accept(b, a);
    require(verdict(b) == 0);
    b.core.tick(0);
    accept(a, b);
    require(verdict(a) == 1);
    const auto replay = b.wire;
    b.core.probes.sign = [](bridge::ByteView, uint8_t *tag) {
        std::fill_n(tag, 16, 43);
        return true;
    };
    a.core.tick(1000);
    accept(b, a);
    b.core.tick(1000);
    accept(a, b);
    require(verdict(a) == 2);
    a.core.tick(2000);
    a.core.receive(b.local, replay, bridge::Delivery::broadcast);
    require(verdict(a) == 2);
    accept(a, b);
    a.core.tick(6000);
    require(verdict(a) == 0);
    a.core.tick(7000);
    require(a.get(bridge::peer_state_property).empty());
}

void full_fleet_probes_leave_room_for_rotating_descriptors()
{
    Radio a(17, 99);
    enable_probes(a);
    for (uint8_t i = 1; i <= 17; ++i) {
        Radio peer(17, i);
        enable_probes(peer);
        peer.core.tick(0);
        a.core.receive(peer.local, peer.wire, bridge::Delivery::broadcast);
    }
    Bytes config{1,1,0,0};
    for (unsigned i = 0; i < 30; ++i) {
        config.push_back(0);
        bridge::number(config, i, 4);
        bridge::number(config, 1, 4);
    }
    a.core.usb(command(3, bridge::advertise_property, config));
    for (unsigned t : {0, 1000}) {
        a.core.tick(t);
        std::string probe;
        auto entries = bridge::parse_descriptors(bridge::parse_radio(a.wire).payload, &probe);
        require(probe.size() == 464 && a.wire.size() <= 1470 && entries.size() == 19);
        require(entries.count({0, t ? 29u : 18u, 1}));
    }
}

int main()
{
    only_fresh_proofs_change_or_renew_the_verdict();
    full_fleet_probes_leave_room_for_rotating_descriptors();
    invalid_delivery_has_no_side_effects();
    outgoing_advertisements_preserve_format_and_retry_after_allocation_failure();
    discovery_bootstraps_without_linux_peer_edits();
    endpoint_lookup_preserves_mac_order_and_independent_expiry();
    fragmented_advertisements_merge_with_independent_leases();
    invalid_advertisements_cannot_register_or_refresh_peers();
    peer_capacity_is_enforced_before_forwarding_discovery();
    the_ncp_selects_only_a_unique_service_server();
    old_handles_cannot_address_a_replaced_peer();
    a_failed_peer_removal_has_bounded_retries();
    route_purge_preserves_usb_encoding_and_relearns_fresh_context();
}
