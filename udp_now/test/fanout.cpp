#include "../../esp_now/common/network_core.hpp"
#include <stdexcept>

using bridge::Bytes;
void require(bool value) { if (!value) throw std::runtime_error("Topic fanout regression"); }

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
    std::vector<const uint8_t *> storage;
    bool accepted = true;
    bridge::NetworkCore core{local, [&](const auto &mac, const auto &wire) {
        sent.push_back(mac);
        functions.push_back(bridge::parse_radio(wire).function);
        storage.push_back(wire.data());
        return accepted;
    }, [&](const auto &value) { replies.push_back(value); return true; }, true};
    Rig()
    {
        learn(first);
        learn(second);
        replies.clear();
    }
    void learn(const Bytes &mac)
    {
        std::string json = "{\"topics\":[{\"name_hash\":\"7d7d7d7d\",\"type_hash\":\"7d7d7d7d\"}]}";
        core.receive(mac, bridge::radio_frame(0, 0x101, mac, Bytes(json.begin(), json.end())));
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
    for (unsigned i = 0; i < 19; ++i) {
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
    for (unsigned i = 1; i <= 19; ++i) {
        rig.core.tick(i);
        rig.core.radio_complete(true);
    }
    require(rig.sent.size() == 19);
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

int main()
{
    shared_frame_and_single_completion();
    submission_failure_does_not_stall_batch();
    malformed_batches_are_atomic();
    capacity_is_per_destination_and_atomic();
    expiry_preserves_newer_batches_and_inflight_storage();
    maximum_batch_fits_one_usb_frame();
    advertisements_and_acks_keep_priority();
}
