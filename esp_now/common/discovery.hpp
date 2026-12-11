#pragma once
#include "radio.hpp"
#include <cJSON.h>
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

inline uint32_t descriptor_hash(const cJSON *entry, const char *key)
{
    auto value = cJSON_GetObjectItemCaseSensitive(entry, key);
    if (!cJSON_IsString(value)) throw std::out_of_range("Advertisement hash type");
    std::string text(value->valuestring);
    if (text.size() != 8 || text.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos)
        throw std::out_of_range("Advertisement hash");
    return std::stoul(text, nullptr, 16);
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

inline std::set<Endpoint> parse_descriptors(const Bytes &bytes)
{
    std::string text(bytes.begin(), bytes.end());
    if (text.find('\0') != std::string::npos) throw std::out_of_range("Advertisement NUL");
    bounded_json(text);
    std::unique_ptr<cJSON, decltype(&cJSON_Delete)> root(
        cJSON_ParseWithOpts(text.c_str(), nullptr, true), cJSON_Delete);
    if (!cJSON_IsObject(root.get())) throw std::out_of_range("Advertisement JSON");
    std::set<Endpoint> result;
    descriptor_group(result, root.get(), "topics", 0);
    descriptor_group(result, root.get(), "services", 1);
    descriptor_group(result, root.get(), "actions", 2);
    return result;
}

class Discovery {
public:
    static constexpr std::size_t capacity = 256;
    using Key = std::pair<Endpoint, Bytes>;
    bool fits(const Bytes &mac, const std::set<Endpoint> &descriptors) const
    {
        std::size_t additions = 0;
        for (const auto &entry : descriptors) additions += !routes_.count({entry, mac});
        return routes_.size() + additions <= capacity;
    }
    void merge(const Bytes &mac, const std::set<Endpoint> &descriptors, uint64_t expires)
    {
        for (const auto &entry : descriptors) routes_[{entry, mac}] = expires;
    }
    std::set<Bytes> destinations(const Endpoint &key, uint64_t now) const
    {
        std::set<Bytes> result;
        for (const auto &[entry, expires] : routes_)
            if (entry.first == key && expires > now) result.insert(entry.second);
        return result;
    }
    void expire(uint64_t now)
    {
        for (auto it = routes_.begin(); it != routes_.end();)
            if (it->second <= now) it = routes_.erase(it); else ++it;
    }
    void forget(const Bytes &mac)
    {
        for (auto it = routes_.begin(); it != routes_.end();)
            if (it->first.second == mac) it = routes_.erase(it); else ++it;
    }
    void clear() { routes_.clear(); }
    uint64_t deadline() const
    {
        uint64_t due = UINT64_MAX;
        for (const auto &entry : routes_) due = std::min(due, entry.second);
        return due;
    }
    const std::map<Key, uint64_t> &entries() const { return routes_; }
private:
    std::map<Key, uint64_t> routes_;
};
}
