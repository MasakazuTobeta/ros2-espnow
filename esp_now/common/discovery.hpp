#pragma once
#include "radio.hpp"
#ifndef BRIDGE_DISCOVERY_NLOHMANN
#include <cJSON.h>
#else
#include <nlohmann/json.hpp>
#endif
#include <array>
#include <map>
#include <memory>
#include <set>
#include <tuple>
#include <string>
#include <algorithm>

namespace bridge {
struct Endpoint {
    uint8_t kind;
    uint32_t name, type;
    bool operator<(const Endpoint &other) const
    { return std::tie(kind, name, type) < std::tie(other.kind, other.name, other.type); }
    bool operator==(const Endpoint &other) const
    { return kind == other.kind && name == other.name && type == other.type; }
};

inline int json_delimiter(char byte)
{
    if (byte == '{' || byte == '[') return 1;
    if (byte == '}' || byte == ']') return -1;
    return 0;
}

inline void bounded_json(const std::string &text)
{
    bool quoted = false, escaped = false;
    int depth = 0;
    for (auto byte : text) {
        if (quoted) {
            if (escaped) escaped = false;
            else if (byte == '\\') escaped = true;
            else if (byte == '"') quoted = false;
            continue;
        }
        if (byte == '"') { quoted = true; continue; }
        depth += json_delimiter(byte);
        if (depth < 0 || depth > 8) throw std::out_of_range("Advertisement JSON depth");
    }
}

inline uint32_t advertisement_hash(const std::string &text)
{
    if (text.size() != 8 || text.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos)
        throw std::out_of_range("Advertisement hash");
    return std::stoul(text, nullptr, 16);
}

#ifndef BRIDGE_DISCOVERY_NLOHMANN
inline uint32_t descriptor_hash(const cJSON *entry, const char *key)
{
    auto value = cJSON_GetObjectItemCaseSensitive(entry, key);
    if (!cJSON_IsString(value)) throw std::out_of_range("Advertisement hash type");
    return advertisement_hash(value->valuestring);
}

inline void descriptor_group(std::set<Endpoint> &result, const cJSON *root, const char *key, uint8_t kind)
{
    auto group = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!group) return;
    if (!cJSON_IsArray(group)) throw std::out_of_range("Advertisement descriptor list");
    const cJSON *entry;
    cJSON_ArrayForEach(entry, group) {
        if (!cJSON_IsObject(entry)) throw std::out_of_range("Advertisement descriptor");
        result.insert({kind, descriptor_hash(entry, "name_hash"), descriptor_hash(entry, "type_hash")});
    }
}

#else
inline void descriptor_group(std::set<Endpoint> &result, const nlohmann::json &root,
                             const char *key, uint8_t kind)
{
    auto group = root.find(key);
    if (group == root.end()) return;
    if (!group->is_array()) throw std::out_of_range("Advertisement descriptor list");
    for (const auto &entry : *group)
        result.insert({kind, advertisement_hash(entry.at("name_hash").get<std::string>()),
                             advertisement_hash(entry.at("type_hash").get<std::string>())});
}
#endif

inline std::set<Endpoint> parse_descriptors(ByteView bytes, std::string *probe = nullptr)
{
    std::string text(bytes.begin(), bytes.end());
    if (text.find('\0') != std::string::npos) throw std::out_of_range("Advertisement NUL");
    bounded_json(text);
    std::set<Endpoint> result;
#ifndef BRIDGE_DISCOVERY_NLOHMANN
    std::unique_ptr<cJSON, decltype(&cJSON_Delete)> root(
        cJSON_ParseWithOpts(text.c_str(), nullptr, true), cJSON_Delete);
    if (!cJSON_IsObject(root.get())) throw std::out_of_range("Advertisement JSON");
    if (probe) {
        auto value = cJSON_GetObjectItemCaseSensitive(root.get(), "probe");
        if (cJSON_IsString(value)) *probe = value->valuestring;
    }
    descriptor_group(result, root.get(), "topics", 0);
    descriptor_group(result, root.get(), "services", 1);
    descriptor_group(result, root.get(), "actions", 2);
#else
    try {
        const auto root = nlohmann::json::parse(text);
        if (!root.is_object()) throw std::out_of_range("Advertisement JSON");
        if (probe && root.contains("probe") && root["probe"].is_string())
            *probe = root["probe"].get<std::string>();
        descriptor_group(result, root, "topics", 0);
        descriptor_group(result, root, "services", 1);
        descriptor_group(result, root, "actions", 2);
    } catch (const nlohmann::json::exception &error) {
        throw std::out_of_range(error.what());
    }
#endif
    return result;
}

using Mac = std::array<uint8_t, 6>;
using Destinations = std::vector<Mac>;

inline Mac fixed_mac(const Bytes &bytes)
{
    Mac mac;
    if (bytes.size() != mac.size()) throw std::out_of_range("MAC length");
    std::copy(bytes.begin(), bytes.end(), mac.begin());
    return mac;
}

class Discovery {
public:
    static constexpr std::size_t capacity = 256;
    // Keep the kind and MAC adjacent so the key fits in 16 bytes on ESP32.
    struct Key {
        uint32_t name, type;
        uint8_t kind;
        Mac mac;
        Key(const Endpoint &key, const Mac &address)
            : name(key.name), type(key.type), kind(key.kind), mac(address) {}
        Endpoint endpoint() const { return {kind, name, type}; }
        bool operator<(const Key &other) const
        {
            return std::tie(kind, name, type, mac) <
                   std::tie(other.kind, other.name, other.type, other.mac);
        }
    };
    bool fits(const Mac &mac, const std::set<Endpoint> &descriptors) const
    {
        std::size_t additions = 0;
        for (const auto &entry : descriptors) additions += !routes_.count({entry, mac});
        return routes_.size() + additions <= capacity;
    }
    void merge(const Mac &mac, const std::set<Endpoint> &descriptors, uint64_t expires)
    {
        bool renewed_earliest = false;
        for (const auto &entry : descriptors) {
            auto &lease = routes_[{entry, mac}];
            if (lease == deadline_ && expires > lease) renewed_earliest = true;
            lease = expires;
            deadline_ = std::min(deadline_, expires);
        }
        if (renewed_earliest) refresh_deadline();
    }
    template<class Visitor>
    void visit(const Endpoint &key, uint64_t now, Visitor visitor) const
    {
        auto it = routes_.lower_bound({key, Mac{}});
        for (; it != routes_.end() && it->first.endpoint() == key; ++it)
            if (it->second > now) visitor(it->first.mac, it->second);
    }
    Destinations destinations(const Endpoint &key, uint64_t now) const
    {
        Destinations result;
        visit(key, now, [&](const Mac &mac, uint64_t) { result.push_back(mac); });
        return result;
    }
    void expire(uint64_t now)
    {
        if (now < deadline_) return;
        erase_entries(routes_, [now](const auto &entry) { return entry.second <= now; });
        refresh_deadline();
    }
    void forget(const Bytes &mac)
    {
        erase_entries(routes_, [mac = fixed_mac(mac)](const auto &entry) { return entry.first.mac == mac; });
        refresh_deadline();
    }
    uint64_t deadline() const { return deadline_; }
private:
    void refresh_deadline()
    {
        deadline_ = UINT64_MAX;
        for (const auto &entry : routes_) deadline_ = std::min(deadline_, entry.second);
    }
    uint64_t deadline_ = UINT64_MAX;
    std::map<Key, uint64_t> routes_;
};
}
