#pragma once

#include <rclcpp/expand_topic_or_service_name.hpp>
#include <rclcpp/qos.hpp>
#include <yaml-cpp/yaml.h>
#include <set>
#include <stdexcept>
#include <string>

namespace host::config {
inline void require_known_keys(const YAML::Node &object, const std::set<std::string> &allowed)
{
    if (!object.IsMap()) throw std::runtime_error("Expected a configuration mapping");
    for (const auto &entry : object)
        if (!allowed.count(entry.first.as<std::string>()))
            throw std::runtime_error("Unknown configuration key: " + entry.first.as<std::string>());
}

inline void register_key(const std::string &key, std::set<std::string> &registrations)
{
    if (!registrations.insert(key).second) throw std::runtime_error("Duplicate registration: " + key);
}

inline void validate_entry(const std::string &kind, const YAML::Node &entry,
                           std::set<std::string> &registrations,
                           const char *node_name, const char *node_namespace)
{
    require_known_keys(entry, {"name", "type", "directions", "role", "qos", "feedback_qos"});
    auto name = entry["name"].as<std::string>();
    const auto resolved = rclcpp::expand_topic_or_service_name(
        name, node_name, node_namespace, kind != "topics");
    if (kind == "topics") {
        if (!entry["directions"].IsSequence() || !entry["directions"].size())
            throw std::runtime_error("Topic directions required");
        for (const auto &direction : entry["directions"])
            register_key(kind + resolved + direction.as<std::string>(), registrations);
    } else {
        auto role = entry["role"].as<std::string>();
        if (role != "client" && role != "server") throw std::runtime_error("Invalid endpoint role");
        register_key(kind + resolved + role, registrations);
    }
}

inline void validate(const YAML::Node &config, const char *node_name, const char *node_namespace)
{
    require_known_keys(config, {"topics", "services", "actions"});
    std::set<std::string> registrations;
    for (const std::string kind : {"topics", "services", "actions"}) {
        auto entries = config[kind];
        if (!entries) continue;
        if (!entries.IsSequence()) throw std::runtime_error(kind + " must be a list");
        for (const auto &entry : entries)
            validate_entry(kind, entry, registrations, node_name, node_namespace);
    }
}

inline void require_policy(const std::string &value, const std::set<std::string> &allowed)
{
    if (!allowed.count(value)) throw std::runtime_error("Invalid QoS policy: " + value);
}

inline rclcpp::QoS qos(const YAML::Node &entry, const char *key = "qos", bool topic = false)
{
    auto settings = entry[key] ? entry[key] : YAML::Node(YAML::NodeType::Map);
    std::set<std::string> keys{"depth", "reliability", "durability", "history"};
    if (topic) keys.insert("lifespan_ms");
    require_known_keys(settings, keys);
    int depth = settings["depth"].as<int>(10);
    auto reliability = settings["reliability"].as<std::string>("reliable");
    auto durability = settings["durability"].as<std::string>("volatile");
    auto history = settings["history"].as<std::string>("keep_last");
    if (depth <= 0) throw std::runtime_error("Invalid QoS depth");
    require_policy(reliability, {"reliable", "best_effort"});
    require_policy(durability, {"volatile", "transient_local"});
    require_policy(history, {"keep_last", "keep_all"});
    rclcpp::QoS value(depth);
    if (history == "keep_all") value.keep_all();
    if (reliability == "best_effort") value.best_effort();
    if (durability == "transient_local") value.transient_local();
    const auto lifespan = settings["lifespan_ms"].as<uint32_t>(0);
    if (lifespan) value.lifespan(rmw_time_t{lifespan / 1000, (lifespan % 1000) * 1000000ULL});
    return value;
}
}  // namespace host::config
