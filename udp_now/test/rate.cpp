#include "../../esp_now/common/network_core.hpp"
#include <stdexcept>
using bridge::Bytes;
void require(bool value) { if (!value) throw std::runtime_error("PHY rate regression"); }
Bytes encoded(uint32_t value) { Bytes out; bridge::number(out, value, 4); return out; }
struct Fixture {
    Bytes local{2,0,0,0,0,1}, remote{2,0,0,0,0,2}, reply;
    bridge::NetworkCore core;
    Fixture() : core(local, [](const auto &, const auto &) { return true; },
        [&](const auto &data) { reply = data; return true; }, true) {}
    Bytes command(unsigned code, unsigned property, const Bytes &value = {})
    {
        Bytes request{0x81}; bridge::packed(request, code); bridge::packed(request, property);
        request.insert(request.end(), value.begin(), value.end());
        core.usb(request);
        bridge::Reader reader(reply);
        require(reader.number(1) == 0x81 && bridge::unpack(reader) == 6);
        auto prop = bridge::unpack(reader);
        require(prop == property || prop == 0);
        return reader.take(reader.remaining());
    }
};
void accepted_and_rejected()
{
    Fixture test;
    require(test.command(2, bridge::rate_property) == encoded(1000));
    for (auto rate : bridge::phy_rates_kbps) {
        require(test.command(3, bridge::rate_property, encoded(rate)) == encoded(rate));
        require(test.command(2, bridge::rate_property) == encoded(rate));
    }
    for (auto invalid : {0u, 249u, 501u, 3000u, 24001u, 36000u, 48000u, 54000u, UINT32_MAX})
        require(test.command(3, bridge::rate_property, encoded(invalid)) == Bytes{3});
    require(test.command(3, bridge::rate_property, {1,2}) == Bytes{3});
    require(test.command(2, bridge::rate_property, {1}) == Bytes{3});
    require(test.command(2, bridge::rate_property) == encoded(24000));
    require(test.command(2, 2000011) == Bytes{2});
    require(test.command(3, 2000011, encoded(250)) == Bytes{2});
}
void failure_and_purge()
{
    Fixture test;
    test.core.set_rate = [](auto, const auto &) { return false; };
    require(test.command(3, bridge::rate_property, encoded(6000)) == Bytes{1});
    require(test.command(2, bridge::rate_property) == encoded(1000));
    test.core.set_rate = [](auto, const auto &) { return true; };
    test.command(3, bridge::rate_property, encoded(250));
    test.command(3, bridge::routes_property);
    require(test.command(2, bridge::rate_property) == encoded(250));
}
void busy_during_send()
{
    Fixture test;
    test.command(3, bridge::advertise_property, Bytes{1,1,0,0});
    test.core.tick(1);
    require(test.command(3, bridge::rate_property, encoded(6000)) == Bytes{12});
    require(test.command(2, bridge::rate_property) == encoded(1000));
    test.core.radio_complete(true);
    require(test.command(3, bridge::rate_property, encoded(6000)) == encoded(6000));
}
void peer_policy_and_rollback()
{
    std::set<Bytes> peers{Bytes{2,0,0,0,0,1}, Bytes{2,0,0,0,0,2}};
    std::map<Bytes, unsigned> rates;
    auto apply = [&](const auto &mac, unsigned rate) { rates[mac] = rate; return true; };
    require(bridge::change_phy_rate(peers, 1000, 6000, apply));
    auto failure = [&](const auto &mac, unsigned rate) {
        if (mac == *peers.rbegin() && rate == 250) return false;
        return apply(mac, rate);
    };
    require(!bridge::change_phy_rate(peers, 6000, 250, failure));
    require(rates.at(*peers.begin()) == 6000 && rates.at(*peers.rbegin()) == 6000);
    require(rates.at(bridge::broadcast) == 6000);
}
void broadcast_policy_without_unicast_peers()
{
    unsigned calls = 0;
    require(bridge::change_phy_rate({}, 1000, 250, [&](const auto &mac, auto rate) {
        require(mac == bridge::broadcast && rate == 250);
        ++calls;
        return true;
    }));
    require(calls == 1);
}
void broadcast_failure_restores_all_peers()
{
    std::set<Bytes> peers{Bytes{2,0,0,0,0,1}};
    std::map<Bytes, unsigned> rates;
    auto apply = [&](const auto &mac, unsigned rate) {
        if (mac == bridge::broadcast && rate == 250) return false;
        rates[mac] = rate;
        return true;
    };
    require(!bridge::change_phy_rate(peers, 6000, 250, apply));
    require(rates.at(*peers.begin()) == 6000 && rates.at(bridge::broadcast) == 6000);
}
void unrecoverable_policy()
{
    std::set<Bytes> peers{Bytes{2,0,0,0,0,1}};
    bool threw = false;
    try { bridge::change_phy_rate(peers, 1000, 6000, [](const auto &, auto) { return false; }); }
    catch (const std::runtime_error &) { threw = true; }
    require(threw);
}
int main()
{
    accepted_and_rejected(); failure_and_purge(); busy_during_send();
    peer_policy_and_rollback(); unrecoverable_policy();
    broadcast_policy_without_unicast_peers(); broadcast_failure_restores_all_peers();
}
