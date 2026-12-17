#pragma once
#include "radio.hpp"
#include <functional>
#include <string>

namespace bridge {
struct PeerState {
    uint64_t seen = UINT64_MAX;
    int8_t rssi = 0;
    uint32_t timeouts = 0;
    Bytes challenge;
    uint64_t checked = 0, valid_until = 0;
    uint8_t verdict = 0;
};

// One proof covers all echoes so each board computes one tag per broadcast.
class KeyProbes {
public:
    std::function<void(uint8_t *, size_t)> random;
    std::function<bool(ByteView, uint8_t *)> sign;

    void reset() { recent_ = {}; }

    template<class Peers>
    std::string make(uint16_t scope, const Bytes &mac, const Peers &peers, uint64_t now)
    {
        if (!sign) return {};
        auto data = prefix(scope, mac);
        data.resize(prefix_size + nonce_size);
        random(data.data() + prefix_size, nonce_size);
        for (const auto &entry : peers) {
            const auto &peer = entry.second;
            if (peer.expires <= now) continue;
            const auto &nonce = peer.state.challenge;
            data.insert(data.end(), nonce.begin(), nonce.end());
        }
        std::array<uint8_t, tag_size> tag{};
        if (!sign(bytes_view(data), tag.data())) return {};
        auto &sent = recent_[++generation_ % recent_.size()];
        sent = {generation_, now, {}};
        std::copy_n(data.begin() + prefix_size, nonce_size, sent.nonce.begin());
        data.insert(data.end(), tag.begin(), tag.end());
        return hex(bytes_view(data).substr(prefix_size));
    }

    void observe(PeerState &peer, uint16_t scope, const Bytes &mac, const std::string &probe,
                 uint64_t now, uint32_t lease) const
    {
        if (!sign) return;
        auto data = prefix(scope, mac);
        if (!decode(probe, data)) {
            peer.challenge.clear();
            peer.verdict = 0;
            return;
        }
        auto body = bytes_view(data).substr(prefix_size);
        peer.challenge.assign(body.begin(), body.begin() + nonce_size);
        auto echoes = body.substr(nonce_size, body.size() - nonce_size - tag_size);
        auto generation = newest(echoes, now);
        if (generation <= peer.checked) return;
        std::array<uint8_t, tag_size> expected{};
        if (!sign(bytes_view(data).substr(0, data.size() - tag_size), expected.data())) return;
        peer.checked = generation;
        peer.valid_until = now + lease;
        peer.verdict = equal(expected, body.substr(body.size() - tag_size)) ? 1 : 2;
    }

private:
    static constexpr size_t nonce_size = 12, tag_size = 16, prefix_size = 12;
    struct Challenge {
        uint64_t generation, sent;
        std::array<uint8_t, nonce_size> nonce;
    };
    std::array<Challenge, 3> recent_{};
    uint64_t generation_ = 0;

    static Bytes prefix(uint16_t scope, const Bytes &mac)
    {
        Bytes data{'A','D','V','1'};
        number(data, scope, 2, true);
        data.insert(data.end(), mac.begin(), mac.end());
        return data;
    }

    uint64_t newest(ByteView echoes, uint64_t now) const
    {
        uint64_t result = 0;
        for (const auto &item : recent_) {
            if (!item.generation || now - item.sent >= 3000) continue;
            for (size_t i = 0; i < echoes.size(); i += nonce_size)
                if (echoes.substr(i, nonce_size) == ByteView(item.nonce.data(), nonce_size))
                    result = std::max(result, item.generation);
        }
        return result;
    }

    static bool equal(const std::array<uint8_t, tag_size> &expected, ByteView tag)
    {
        volatile uint8_t difference = 0;
        for (size_t i = 0; i < tag_size; ++i) difference |= expected[i] ^ tag[i];
        return difference == 0;
    }

    static std::string hex(ByteView bytes)
    {
        static constexpr char digits[] = "0123456789abcdef";
        std::string result;
        result.reserve(2 * bytes.size());
        for (auto byte : bytes) {
            result += digits[byte >> 4];
            result += digits[byte & 15];
        }
        return result;
    }

    static bool decode(const std::string &text, Bytes &data)
    {
        const auto size = text.size() / 2;
        if (text.size() % 2 || size < nonce_size + tag_size ||
            size > (native_peer_capacity + 1) * nonce_size + tag_size ||
            (size - tag_size) % nonce_size) return false;
        constexpr std::string_view digits = "0123456789abcdef";
        for (size_t i = 0; i < text.size(); i += 2) {
            auto hi = digits.find(text[i]), lo = digits.find(text[i + 1]);
            if (hi >= 16 || lo >= 16) return false;
            data.push_back(uint8_t(hi * 16 + lo));
        }
        return true;
    }
};
}
