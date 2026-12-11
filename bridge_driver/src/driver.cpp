#include "link.hpp"
#include "serial_events.hpp"
#include "service_events.hpp"
#include "boot_tool.hpp"
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <filesystem>
#include "rpc.hpp"
#include "filtered_subscription.hpp"
#include "config.hpp"
#include <action_msgs/srv/cancel_goal.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <random>
#include <rclcpp/serialization.hpp>
#include <cmath>
#include <csignal>
#include <rclcpp/version.h>
#include <rclcpp/parameter_event_handler.hpp>
#include <limits>

namespace host {
uint32_t hash(const std::string &text)
{
    uint32_t value = 0xffffffff;
    for (auto byte : text) {
        value ^= uint8_t(byte);
        for (unsigned i = 0; i < 8; ++i)
            value = (value >> 1) ^ ((value & 1) ? 0xedb88320 : 0);
    }
    return value ^ 0xffffffff;
}
std::string hexadecimal(uint32_t value)
{
    std::ostringstream out;
    out << std::hex << std::setw(8) << std::setfill('0') << value;
    return out.str();
}
std::string json_string(const std::string &value)
{
    std::ostringstream out;
    out << '"';
    for (unsigned char byte : value) {
        if (byte == '"' || byte == '\\') out << '\\' << byte;
        else if (byte < 0x20)
            out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << unsigned(byte);
        else out << byte;
    }
    out << '"';
    return out.str();
}
struct Topic {
    std::string name, type;
    uint32_t name_hash, type_hash;
    bool tx = false, rx = false;
    rclcpp::GenericPublisher::SharedPtr publisher;
    rclcpp::GenericSubscription::SharedPtr subscription;
};
struct Peer {
    uint64_t expires = 0;
    bool installed = false;
    std::map<std::string, uint64_t> routes;
};
struct Goal {
    Bytes uuid, mac;
    uint32_t name_hash, type_hash;
    bool remote;
    uint64_t expires = 0;
    Bytes result;
};
struct Action {
    std::string name, type;
    uint32_t name_hash, type_hash;
    bool remote;
    std::shared_ptr<TypeLibrary> library;
    std::shared_ptr<Message> feedback;
    rclcpp::GenericPublisher::SharedPtr publisher;
    rclcpp::GenericSubscription::SharedPtr subscription;
    rclcpp::Publisher<action_msgs::msg::GoalStatusArray>::SharedPtr status_publisher;
    rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr status_subscription;
    std::map<Bytes, action_msgs::msg::GoalStatus> statuses;
};
struct Pending {
    Rpc *rpc;
    rmw_request_id_t header;
    Bytes mac;
    uint64_t deadline;
    Bytes goal;
};
struct RemoteCall { Bytes id, mac; uint64_t deadline; Bytes goal; };
struct DeferredRequest { bridge::RadioFrame frame; uint64_t deadline; };

class Driver : public rclcpp::Node {
public:
    Driver() : Node("espnow_driver"),
               link_(declare_parameter<std::string>("port", "/dev/ttyACM0"))
    {
        timeout_ = declare_parameter<double>("response_timeout_sec", 10.0) * 1000;
        discovery_timeout_ = declare_parameter<double>("discovery_timeout_sec", 5.0) * 1000;
        if (!std::isfinite(timeout_) || !std::isfinite(discovery_timeout_) ||
            timeout_ <= 0 || discovery_timeout_ <= 0) throw std::runtime_error("Timeout must be positive");
        std::size_t domain;
        check(rcl_node_get_domain_id(get_node_base_interface()->get_rcl_node_handle(), &domain),
              "domain");
        channel_ = domain % 11 + 1;
        auto protocol = declare_parameter<std::string>("protocol_namespace", "ros2-espnow");
        auto scope = protocol + "-" + std::to_string(domain);
        scope_ = bridge::crc(Bytes(scope.begin(), scope.end()));
        session_ = std::random_device{}();
        retention_ = declare_parameter<double>("result_retention_sec", 60.0) * 1000;
        recovery_ = declare_parameter<double>("goal_recovery_sec", 10.0) * 1000;
        load(YAML::LoadFile(declare_parameter<std::string>("config_file", "")));
        if (!link_.is_open()) {
            offline_ = true;
            last_error_ = "Cannot open configured serial port";
        }
        setup_usb_services();
        link_.ready = [this]() {
            last_mac_ = link_.mac;
            profile_version_ = link_.profile_version;
            radio_payload_limit_ = link_.radio_payload_limit;
            peer_limit_ = link_.peer_limit;
            synchronized_ = false;
            link_.command(3, bridge::peers_property);
            configure();
        };
        link_.incoming = [this](const Bytes &value) {
            try { receive(value); }
            catch (const std::exception &error) {
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                    "Discarding invalid radio payload: %s", error.what());
            }
        };
        link_.pressure = [this](size_t used, size_t capacity) {
            RCLCPP_WARN(get_logger(), "USB send queue occupancy high (%zu/%zu commands)", used, capacity);
        };
        serial_events_ = std::make_shared<SerialEvents>([this]() { tick(true); });
        get_node_waitables_interface()->add_waitable(serial_events_, nullptr);
        link_.watch = [events = serial_events_](int descriptor) { events->watch(descriptor); };
        link_.blocked = [events = serial_events_](bool writing) { events->writing(writing); };
        serial_events_->watch(link_.descriptor());
        link_.command(2, bridge::info_property);
        setup_service_events();
        setup_maintenance_timer();
    }
private:
    using SetBootloader = std_srvs::srv::SetBool;
    using ConnectionState = std_srvs::srv::Trigger;
    void setup_service_events()
    {
        service_events_ = std::make_shared<ServiceEvents>(rpcs_,
            [this](Rpc &rpc) { service_ready(rpc); });
        for (auto &rpc : rpcs_) {
            if (rpc->kind != "services") continue;
            rpc->topology_changed = [events = std::weak_ptr<ServiceEvents>(service_events_)] {
                if (auto current = events.lock()) current->changed();
            };
        }
        get_node_waitables_interface()->add_waitable(service_events_, nullptr);
    }
    void service_ready(Rpc &rpc)
    {
        try {
            expire_pending();
            expire(remote_calls_);
            poll_rpc(rpc);
        } catch (const std::exception &error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                                 "Service readiness: %s", error.what());
        }
    }
    void setup_maintenance_timer()
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.description = "Timeout and reconnection check period in microseconds; USB I/O is event driven";
        descriptor.integer_range.resize(1);
        descriptor.integer_range[0].from_value = 1;
        descriptor.integer_range[0].to_value = std::numeric_limits<int>::max();
        auto interval = declare_parameter<int>("maintenance_interval_us", 1000, descriptor);
        set_maintenance_timer(interval);
        parameter_events_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
        maintenance_parameter_ = parameter_events_->add_parameter_callback("maintenance_interval_us",
            [this](const rclcpp::Parameter &parameter) { set_maintenance_timer(parameter.as_int()); });
    }
    void set_maintenance_timer(int64_t interval)
    {
        auto timer = create_wall_timer(std::chrono::microseconds(interval), [this]() { tick(); });
        if (timer_) timer_->cancel();
        timer_ = std::move(timer);
    }
    void setup_usb_services()
    {
        esptool_path_ = declare_parameter<std::string>("esptool_path", "esptool.py");
        auto seconds = declare_parameter<double>("mode_switch_timeout_sec", 10.0);
        if (!std::isfinite(seconds) || seconds <= 0 || seconds > 300)
            throw std::runtime_error("Mode switch timeout must be in (0, 300] seconds");
        mode_timeout_ = static_cast<uint64_t>(seconds * 1000);
        mode_service_ = create_service<SetBootloader>("~/set_bootloader",
            [this](std::shared_ptr<rmw_request_id_t> header,
                   std::shared_ptr<SetBootloader::Request> request) {
                switch_mode(header, request->data);
            });
        state_service_ = create_service<ConnectionState>("~/get_connection_state",
            [this](const std::shared_ptr<ConnectionState::Request>,
                   std::shared_ptr<ConnectionState::Response> response) {
                connection_state(*response);
            });
    }
    std::string mac_text() const
    {
        std::ostringstream mac;
        for (auto byte : last_mac_) {
            if (mac.tellp() > 0) mac << ':';
            mac << std::hex << std::setw(2) << std::setfill('0') << unsigned(byte);
        }
        return mac.str();
    }
    void connection_state(ConnectionState::Response &response)
    {
        std::error_code error;
        bool available = std::filesystem::exists(link_.path(), error);
        bool connected = available && synchronized_ && !paused_;
        std::string boot = "null";
        if (available && (bootloader_ || connected)) boot = bootloader_ ? "true" : "false";
        std::ostringstream json;
        json << std::boolalpha << "{\"port\":" << json_string(link_.path())
             << ",\"port_available\":" << available
             << ",\"connected\":" << connected
             << ",\"disconnect_count\":" << disconnect_count_
             << ",\"switching\":" << bool(mode_request_)
             << ",\"mode\":" << json_string(current_mode(available))
             << ",\"bootloader\":" << boot
             << ",\"mac\":" << json_string(mac_text())
             << ",\"info_cached\":" << !connected
             << ",\"profile_version\":" << profile_version_
             << ",\"radio_payload_limit\":" << radio_payload_limit_
             << ",\"peer_limit\":" << peer_limit_
             << ",\"tx_queue_depth\":" << link_.queued_commands()
             << ",\"tx_queue_capacity\":" << Link::queue_capacity
             << ",\"tx_inflight\":" << link_.in_flight()
             << ",\"tx_topic_messages\":" << tx_topic_messages_
             << ",\"last_error\":" << json_string(last_error_) << "}";
        response.success = true;
        response.message = json.str();
    }
    std::string current_mode(bool port_available) const
    {
        if (mode_request_) return "switching";
        if (!port_available) return "disconnected";
        if (bootloader_) return "bootloader";
        if (synchronized_) return "running";
        return paused_ ? "unknown" : "disconnected";
    }
    void mode_response(const std::shared_ptr<rmw_request_id_t> &header,
                       bool success, const std::string &message)
    {
        SetBootloader::Response response;
        response.success = success;
        response.message = message;
        try { mode_service_->send_response(*header, response); }
        catch (const std::exception &error) {
            RCLCPP_ERROR(get_logger(), "Cannot send mode response: %s", error.what());
        }
    }
    void switch_mode(const std::shared_ptr<rmw_request_id_t> &header, bool bootloader)
    {
        if (mode_request_) { mode_response(header, false, "Mode switch already in progress"); return; }
        if (!bootloader && synchronized_) {
            mode_response(header, true, "Application already connected");
            return;
        }
        mode_request_ = header;
        target_bootloader_ = bootloader;
        mode_deadline_ = milliseconds() + mode_timeout_;
        disconnect();
        link_.suspend();
        paused_ = true;
        bootloader_ = false;
        tool_done_ = false;
        last_error_.clear();
        try { boot_tool_.start(esptool_path_, link_.path(), bootloader); }
        catch (const std::exception &error) { finish_mode(false, error.what()); }
    }
    void finish_mode(bool success, const std::string &message)
    {
        if (!success) {
            boot_tool_.cancel();
            disconnect();
            link_.suspend();
            paused_ = true;
            bootloader_ = false;
            last_error_ = message;
        }
        auto header = mode_request_;
        mode_request_.reset();
        mode_response(header, success, message);
    }
    void mode_tick()
    {
        if (!mode_request_) return;
        try {
            if (milliseconds() >= mode_deadline_) {
                finish_mode(false, "Mode switch timed out; device mode is unknown");
                return;
            }
            if (!tool_done_) poll_mode_tool();
            if (mode_request_ && tool_done_ && !target_bootloader_ && synchronized_)
                finish_mode(true, "Application connected and configuration restored");
        } catch (const std::exception &error) { finish_mode(false, error.what()); }
    }
    void poll_mode_tool()
    {
        auto result = boot_tool_.poll();
        if (!result) return;
        if (*result) {
            finish_mode(false, "esptool failed with exit code " + std::to_string(*result));
            return;
        }
        tool_done_ = true;
        if (target_bootloader_) {
            bootloader_ = true;
            finish_mode(true, "ROM bootloader responded; serial forwarding paused");
        } else {
            paused_ = false;
            next_reconnect_ = 0;
        }
    }
    void load(const YAML::Node &config)
    {
        config::validate(config, get_name(), get_namespace());
        for (const auto &entry : config["topics"]) add_topic(entry);
        for (const auto &entry : config["services"]) add_service(entry);
        for (const auto &entry : config["actions"]) add_action(entry);
    }
    rclcpp::GenericSubscription::SharedPtr filtered_subscription(
        const std::string &name, const std::string &type, const rclcpp::QoS &quality,
        std::function<void(std::shared_ptr<rclcpp::SerializedMessage>)> callback)
    {
        auto library = rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp");
#if RCLCPP_VERSION_MAJOR >= 28
        rclcpp::AnySubscriptionCallback<rclcpp::SerializedMessage> dispatch;
        dispatch.set(callback);
#else
        auto dispatch = callback;
#endif
        auto sub = std::make_shared<FilteredSubscription>(
            get_node_base_interface().get(), library, name, type, quality, dispatch,
            rclcpp::SubscriptionOptions());
        sub->reject = [this](const rclcpp::MessageInfo &info) {
            for (const auto &topic : topics_) {
                if (!topic->publisher) continue;
                bool equal = false;
                auto gid = topic->publisher->get_gid();
                auto result = rmw_compare_gids_equal(
                    &gid, &info.get_rmw_message_info().publisher_gid, &equal);
                if (result == RMW_RET_OK && equal) return true;
            }
            return false;
        };
        get_node_topics_interface()->add_subscription(sub, nullptr);
        return sub;
    }
    void add_topic(const YAML::Node &entry)
    {
        auto item = std::make_shared<Topic>();
        item->name = entry["name"].as<std::string>();
        item->type = entry["type"].as<std::string>();
        item->name_hash = hash(item->name);
        item->type_hash = hash(item->type);
        for (const auto &direction : entry["directions"]) {
            auto text = direction.as<std::string>();
            if (text != "rx" && text != "tx") throw std::runtime_error("Invalid direction");
            item->rx |= text == "rx";
            item->tx |= text == "tx";
        }
        const auto quality = config::qos(entry);
        if (item->rx) item->publisher = create_generic_publisher(item->name, item->type, quality);
        if (item->tx) {
            item->subscription = filtered_subscription(item->name, item->type, quality,
                [this, weak = std::weak_ptr<Topic>(item)](std::shared_ptr<rclcpp::SerializedMessage> message) {
                    auto item = weak.lock();
                    if (!item) return;
                    ++tx_topic_messages_;
                    const auto &raw = message->get_rcl_serialized_message();
                    Bytes body;
                    bridge::number(body, item->name_hash, 4, true);
                    bridge::number(body, item->type_hash, 4, true);
                    body.insert(body.end(), raw.buffer, raw.buffer + raw.buffer_length);
                    for (const auto &mac : destinations("topics", item->name_hash, item->type_hash))
                        send(mac, 0x201, body);
                });
        }
        topics_.push_back(item);
    }
    void rpc(const std::string &name, const std::string &type, bool remote,
             uint32_t name_hash, uint32_t type_hash, uint16_t operation, const std::string &kind,
             const rmw_qos_profile_t &quality = rmw_qos_profile_services_default)
    {
        auto item = std::make_unique<Rpc>(get_node_base_interface()->get_rcl_node_handle(),
                                          name, type, remote, quality);
        item->name_hash = name_hash;
        item->type_hash = type_hash;
        item->operation = operation;
        item->kind = kind;
        rpcs_.push_back(std::move(item));
    }
    void add_service(const YAML::Node &entry)
    {
        auto name = entry["name"].as<std::string>();
        auto type = entry["type"].as<std::string>();
        rpc(name, type, entry["role"].as<std::string>() == "client",
            hash(name), hash(type), 0x301, "services", config::qos(entry).get_rmw_qos_profile());
    }
    void add_action(const YAML::Node &entry)
    {
        auto name = entry["name"].as<std::string>();
        auto type = entry["type"].as<std::string>();
        bool remote = entry["role"].as<std::string>() == "client";
        auto action = std::make_shared<Action>();
        action->name = name;
        action->type = type;
        action->name_hash = hash(name);
        action->type_hash = hash(type);
        auto quality = config::qos(entry).get_rmw_qos_profile();
        rpc(name + "/_action/send_goal", type + "_SendGoal", remote,
            action->name_hash, action->type_hash, 0x401, "actions", quality);
        rpc(name + "/_action/cancel_goal", "action_msgs/srv/CancelGoal", remote,
            action->name_hash, action->type_hash, 0x403, "actions", quality);
        rpc(name + "/_action/get_result", type + "_GetResult", remote,
            action->name_hash, action->type_hash, 0x405, "actions", quality);
        action->remote = remote;
        action->library = std::make_shared<TypeLibrary>(type);
        action->feedback = std::make_shared<Message>(*action->library, "_FeedbackMessage");
        setup_updates(action, config::qos(entry, "feedback_qos"));
        actions_.push_back(action);
    }
    void setup_updates(const std::shared_ptr<Action> &action, const rclcpp::QoS &feedback_qos)
    {
        auto feedback_name = action->name + "/_action/feedback";
        auto status_name = action->name + "/_action/status";
        if (action->remote) {
            action->publisher = create_generic_publisher(
                feedback_name, action->type + "_FeedbackMessage", feedback_qos);
            action->status_publisher = create_publisher<action_msgs::msg::GoalStatusArray>(
                status_name, rclcpp::QoS(1).transient_local());
        } else {
            action->subscription = create_generic_subscription(
                feedback_name, action->type + "_FeedbackMessage", feedback_qos,
                [this, weak = std::weak_ptr<Action>(action)](std::shared_ptr<rclcpp::SerializedMessage> message) {
                    auto action = weak.lock();
                    if (!action) return;
                    const auto &raw = message->get_rcl_serialized_message();
                    Bytes data(raw.buffer, raw.buffer + raw.buffer_length);
                    action->feedback->deserialize(data);
                    update_send(*action, action->feedback->uuid(), 0x410, data);
                });
            action->status_subscription = create_subscription<action_msgs::msg::GoalStatusArray>(
                status_name, rclcpp::QoS(1).transient_local(),
                [this, weak = std::weak_ptr<Action>(action)](action_msgs::msg::GoalStatusArray::SharedPtr status) {
                    auto action = weak.lock();
                    if (!action) return;
                    for (const auto &goal : status->status_list) {
                        rclcpp::SerializedMessage serialized;
                        rclcpp::Serialization<action_msgs::msg::GoalStatus> codec;
                        codec.serialize_message(&goal, &serialized);
                        const auto &raw = serialized.get_rcl_serialized_message();
                        const auto &uuid = goal.goal_info.goal_id.uuid;
                        update_send(*action, Bytes(uuid.begin(), uuid.end()), 0x411,
                                    Bytes(raw.buffer, raw.buffer + raw.buffer_length));
                    }
                });
        }
    }
    std::string goal_key(uint32_t name, uint32_t type, const Bytes &uuid)
    {
        return route_key("actions", name, type) + "/" + std::string(uuid.begin(), uuid.end());
    }
    void update_send(Action &action, const Bytes &uuid, uint16_t operation, const Bytes &data)
    {
        auto found = goals_.find(goal_key(action.name_hash, action.type_hash, uuid));
        if (found == goals_.end() || found->second.remote) return;
        Bytes payload;
        bridge::number(payload, action.name_hash, 4, true);
        bridge::number(payload, action.type_hash, 4, true);
        payload.insert(payload.end(), data.begin(), data.end());
        send(found->second.mac, operation, payload);
    }
    void update_received(const bridge::RadioFrame &frame)
    {
        bridge::Reader reader(frame.payload);
        auto name = reader.number(4, true);
        auto type = reader.number(4, true);
        auto data = reader.take(reader.remaining());
        for (auto &action : actions_) {
            if (!action->remote || action->name_hash != name || action->type_hash != type) continue;
            if (frame.function == 0x410) feedback_received(*action, frame.source, data);
            else status_received(*action, frame.source, data);
        }
    }
    bool owns_goal(Action &action, const Bytes &mac, const Bytes &uuid)
    {
        auto goal = goals_.find(goal_key(action.name_hash, action.type_hash, uuid));
        return goal != goals_.end() && goal->second.mac == mac;
    }
    void feedback_received(Action &action, const Bytes &mac, const Bytes &data)
    {
        action.feedback->deserialize(data);
        if (!owns_goal(action, mac, action.feedback->uuid())) return;
        rclcpp::SerializedMessage message(data.size());
        auto &raw = message.get_rcl_serialized_message();
        std::copy(data.begin(), data.end(), raw.buffer);
        raw.buffer_length = data.size();
        action.publisher->publish(message);
    }
    void status_received(Action &action, const Bytes &mac, const Bytes &data)
    {
        rclcpp::SerializedMessage message(data.size());
        auto &raw = message.get_rcl_serialized_message();
        std::copy(data.begin(), data.end(), raw.buffer);
        raw.buffer_length = data.size();
        action_msgs::msg::GoalStatus status;
        rclcpp::Serialization<action_msgs::msg::GoalStatus> codec;
        codec.deserialize_message(&message, &status);
        auto &id = status.goal_info.goal_id.uuid;
        Bytes uuid(id.begin(), id.end());
        if (!owns_goal(action, mac, uuid)) return;
        action.statuses[uuid] = status;
        publish_status(action);
    }
    void publish_status(Action &action)
    {
        action_msgs::msg::GoalStatusArray array;
        for (const auto &item : action.statuses) array.status_list.push_back(item.second);
        action.status_publisher->publish(array);
    }
    std::string route_key(const std::string &kind, uint32_t name, uint32_t type)
    {
        return kind + "/" + hexadecimal(name) + "/" + hexadecimal(type);
    }
    std::set<Bytes> destinations(const std::string &kind, uint32_t name, uint32_t type)
    {
        std::set<Bytes> result;
        auto key = route_key(kind, name, type);
        for (const auto &[mac, peer] : peers_) {
            auto route = peer.routes.find(key);
            if (peer.installed && route != peer.routes.end() && route->second > milliseconds())
                result.insert(mac);
        }
        return result;
    }
    void descriptor(Bytes &config, uint8_t kind, uint32_t name, uint32_t type)
    {
        config.push_back(kind);
        bridge::number(config, name, 4);
        bridge::number(config, type, 4);
    }
    void configure()
    {
        Bytes config{1, channel_};
        bridge::number(config, scope_, 2);
        for (const auto &topic : topics_)
            if (topic->rx) descriptor(config, 0, topic->name_hash, topic->type_hash);
        for (const auto &item : rpcs_)
            if (!item->remote && item->available() && item->operation != 0x403 &&
                item->operation != 0x405)
                descriptor(config, item->kind == "actions" ? 2 : 1,
                           item->name_hash, item->type_hash);
        if (config != configuration_) {
            configuration_ = config;
            link_.command(3, bridge::advertise_property, config,
                [this](unsigned status) { configured(status); });
        }
    }
    void configured(unsigned status)
    {
        if (status) throw std::runtime_error("Advertisement configuration rejected");
        synchronized_ = true;
        last_error_.clear();
    }
    bool send(const Bytes &mac, uint16_t operation, const Bytes &body,
              const Bytes &request_id = {}, uint64_t deadline = 0)
    {
        if (paused_ || link_.mac.empty()) return false;
        auto frame = bridge::radio_frame(scope_, operation, link_.mac, body);
        if (frame.size() > 1470) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                "Oversized frame (%zu bytes, limit 1470)", frame.size());
            return false;
        }
        Bytes value = mac;
        bridge::number(value, frame.size(), 2);
        value.insert(value.end(), frame.begin(), frame.end());
        if (link_.full()) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000, "Dropping frame: USB queue full");
            return false;
        }
        link_.command(3, bridge::stream_property, std::move(value), [this](unsigned status) {
            if (status)
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                    "Radio submission failed (status %u)", status);
        }, request_id, deadline);
        return true;
    }
    void advertise_received(const bridge::RadioFrame &frame)
    {
        auto data = YAML::Load(std::string(frame.payload.begin(), frame.payload.end()));
        std::vector<std::string> keys;
        for (const std::string kind : {"topics", "services", "actions"}) {
            for (const auto &entry : data[kind])
                keys.push_back(kind + "/" + entry["name_hash"].as<std::string>() + "/" +
                               entry["type_hash"].as<std::string>());
        }
        if (!peers_.count(frame.source) && !register_peer(frame.source)) return;
        auto &peer = peers_.at(frame.source);
        peer.expires = milliseconds() + discovery_timeout_;
        for (const auto &key : keys) peer.routes[key] = peer.expires;
    }
    bool register_peer(const Bytes &mac)
    {
        if (peers_.size() >= 20) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Unicast peer table full");
            return false;
        }
        link_.command(4, bridge::peers_property, mac, [this, mac](unsigned status) {
            if (status) {
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                    "Peer registration failed (status %u)", status);
                peers_.erase(mac);
            } else peers_.at(mac).installed = true;
        });
        peers_.emplace(mac, Peer{});
        return true;
    }
    void expire_peers()
    {
        std::set<Bytes> busy;
        for (const auto &entry : pending_) busy.insert(entry.second.mac);
        for (const auto &entry : remote_calls_) busy.insert(entry.second.mac);
        for (const auto &entry : goals_)
            if (entry.second.result.empty()) busy.insert(entry.second.mac);
        auto now = milliseconds();
        for (auto it = peers_.begin(); it != peers_.end();) {
            expire_routes(it->second, now);
            if (it->second.installed && it->second.expires <= now && !busy.count(it->first)) {
                link_.command(5, bridge::peers_property, it->first);
                it = peers_.erase(it);
            } else ++it;
        }
    }
    void expire_routes(Peer &peer, uint64_t now)
    {
        for (auto it = peer.routes.begin(); it != peer.routes.end();) {
            if (it->second <= now) it = peer.routes.erase(it);
            else ++it;
        }
    }
    void receive(const Bytes &value)
    {
        bridge::Reader reader(value);
        auto source = reader.take(6);
        reader.take(7);
        auto frame = bridge::parse_radio(reader.take(reader.number(2)));
        if (link_.mac.empty() || frame.scope != scope_ || source != frame.source) return;
        if (frame.function == 0x101) { advertise_received(frame); return; }
        if (frame.function == 0x201) { topic_received(frame); return; }
        if (frame.function == 0x410 || frame.function == 0x411) {
            update_received(frame);
            return;
        }
        if (bridge::request_code(frame.function)) {
            request_received(frame);
            return;
        }
        if (bridge::response_code(frame.function)) response_received(frame);
    }
    bool installed(const Bytes &mac) const
    {
        auto peer = peers_.find(mac);
        return peer != peers_.end() && peer->second.installed;
    }
    void topic_received(const bridge::RadioFrame &frame)
    {
        bridge::Reader reader(frame.payload);
        auto name = reader.number(4, true);
        auto type = reader.number(4, true);
        auto body = reader.take(reader.remaining());
        rclcpp::SerializedMessage message(body.size());
        auto &raw = message.get_rcl_serialized_message();
        std::copy(body.begin(), body.end(), raw.buffer);
        raw.buffer_length = body.size();
        for (auto &topic : topics_)
            if (topic->rx && topic->name_hash == name && topic->type_hash == type)
                topic->publisher->publish(message);
    }
    void request_received(const bridge::RadioFrame &frame)
    {
        if (!installed(frame.source)) { defer_request(frame); return; }
        bridge::Reader reader(frame.payload);
        auto id = reader.take(8);
        auto name = reader.number(4, true);
        auto type = reader.number(4, true);
        auto body = reader.take(reader.remaining());
        for (auto &item : rpcs_) {
            if (item->remote || item->operation != frame.function ||
                item->name_hash != name || item->type_hash != type) continue;
            if (remote_calls_.size() >= 100) {
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000, "Remote call table full");
                return;
            }
            item->request.deserialize(body);
            accept_request(*item, frame.source, id);
        }
    }
    void defer_request(const bridge::RadioFrame &frame)
    {
        if (deferred_requests_.size() >= 50) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000, "Deferred request queue full");
            return;
        }
        if (!peers_.count(frame.source) && !register_peer(frame.source)) return;
        peers_.at(frame.source).expires = milliseconds() + discovery_timeout_;
        deferred_requests_.push_back({frame, milliseconds() + uint64_t(timeout_)});
    }
    void drain_deferred_requests()
    {
        for (auto it = deferred_requests_.begin(); it != deferred_requests_.end();) {
            if (it->deadline <= milliseconds()) {
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                    "Request expired while waiting for peer registration");
                it = deferred_requests_.erase(it);
            } else if (installed(it->frame.source)) {
                auto frame = std::move(it->frame);
                it = deferred_requests_.erase(it);
                request_received(frame);
            } else ++it;
        }
    }
    void accept_request(Rpc &item, const Bytes &mac, const Bytes &id)
    {
        Bytes uuid = item.kind == "actions" ? item.request.uuid() : Bytes{};
        auto key = goal_key(item.name_hash, item.type_hash, uuid);
        if (item.operation == 0x401 && goals_.count(key)) {
            item.response.reset();
            Bytes payload = id;
            auto rejected = item.response.serialize();
            payload.insert(payload.end(), rejected.begin(), rejected.end());
            send(mac, 0x402, payload);
            return;
        }
        auto sequence = item.call();
        if (item.operation == 0x401)
            goals_[key] = {uuid, mac, item.name_hash, item.type_hash, false, 0, {}};
        remote_calls_[{&item, sequence}] = {id, mac, milliseconds() + uint64_t(timeout_), uuid};
    }
    void response_received(const bridge::RadioFrame &frame)
    {
        bridge::Reader reader(frame.payload);
        auto id = reader.take(8);
        auto found = pending_.find(id);
        if (found == pending_.end()) return;
        auto &call = found->second;
        if (call.mac != frame.source || frame.function != call.rpc->operation + 1) return;
        auto body = reader.take(reader.remaining());
        call.rpc->response.deserialize(body);
        if (call.rpc->operation == 0x405 && !call.goal.empty())
            cache_result(*call.rpc, call.goal, body);
        if (call.rpc->operation == 0x401 &&
            !*static_cast<bool *>(call.rpc->response.data))
            remove_goal(*call.rpc, call.goal);
        call.rpc->answer(call.header);
        pending_.erase(found);
    }
    void cache_result(Rpc &item, const Bytes &uuid, const Bytes &body)
    {
        auto found = goals_.find(goal_key(item.name_hash, item.type_hash, uuid));
        if (found == goals_.end() || !found->second.result.empty()) return;
        auto status = *static_cast<int8_t *>(item.response.data);
        if (status < 4 || status > 6) return;
        found->second.result = body;
        found->second.expires = milliseconds() + retention_;
    }
    Bytes next_id()
    {
        Bytes id;
        bridge::number(id, session_, 4, true);
        bridge::number(id, sequence_++, 4, true);
        if (!sequence_) session_ = std::random_device{}();
        return id;
    }
    void poll_rpc(Rpc &item)
    {
        if (item.remote) poll_local_request(item); else poll_local_response(item);
    }
    void poll_local_request(Rpc &item)
    {
        auto targets = destinations(item.kind, item.name_hash, item.type_hash);
        availability(item, targets.size());
        rmw_request_id_t header;
        if (!item.take_request(header)) return;
        if (!admit(item, header, targets.size())) return;
        Bytes uuid;
        if (item.kind == "actions") uuid = item.request.uuid();
        Bytes mac = targets.empty() ? Bytes{} : *targets.begin();
        if (item.kind == "actions" && !action_request(item, header, uuid, mac)) return;
        forward_request(item, header, uuid, mac);
    }
    void availability(Rpc &item, std::size_t count)
    {
        if (count > 1 && !item.conflict)
            RCLCPP_ERROR(get_logger(), "Multiple remote servers for %s", item.name.c_str());
        item.conflict = count > 1;
        bool has_pending = std::any_of(pending_.begin(), pending_.end(),
            [&](const auto &entry) { return entry.second.rpc == &item; });
        item.expose(count == 1 || has_pending || has_goal(item));
    }
    void forward_request(Rpc &item, rmw_request_id_t header, const Bytes &uuid, const Bytes &mac)
    {
        if (pending_.size() >= 100) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000, "Pending call table full");
            return;
        }
        auto id = next_id();
        Bytes payload = id;
        bridge::number(payload, item.name_hash, 4, true);
        bridge::number(payload, item.type_hash, 4, true);
        auto body = item.request.serialize();
        payload.insert(payload.end(), body.begin(), body.end());
        auto deadline = milliseconds() + uint64_t(timeout_);
        if (send(mac, item.operation, payload, id, deadline)) {
            pending_[id] = {&item, header, mac, deadline, uuid};
            if (item.operation == 0x401)
                goals_[goal_key(item.name_hash, item.type_hash, uuid)] =
                    {uuid, mac, item.name_hash, item.type_hash, true, 0, {}};
        }
    }
    bool admit(Rpc &item, rmw_request_id_t header, std::size_t targets)
    {
        if (item.kind == "services" && targets != 1) return false;
        if (item.operation == 0x401 && targets != 1) {
            item.response.reset();
            *static_cast<bool *>(item.response.data) = false;
            item.answer(header);
            return false;
        }
        return true;
    }
    bool action_request(Rpc &item, rmw_request_id_t header, const Bytes &uuid, Bytes &mac)
    {
        auto key = goal_key(item.name_hash, item.type_hash, uuid);
        if (item.operation == 0x401) {
            if (goals_.size() >= 1000 || goals_.count(key)) {
                *static_cast<bool *>(item.response.data) = false;
                item.answer(header);
                return false;
            }
            return true;
        }
        if (item.operation == 0x403 && invalid_cancel(item, header)) return false;
        auto found = goals_.find(key);
        if (found == goals_.end()) {
            unknown_goal(item, header);
            return false;
        }
        if (item.operation == 0x405 && !found->second.result.empty()) {
            item.response.deserialize(found->second.result);
            item.answer(header);
            return false;
        }
        mac = found->second.mac;
        auto live = destinations("actions", item.name_hash, item.type_hash);
        return live.count(mac);

    }
    bool invalid_cancel(Rpc &item, rmw_request_id_t header)
    {
        auto request = static_cast<action_msgs::srv::CancelGoal::Request *>(item.request.data);
        auto &info = request->goal_info;
        bool zero = std::all_of(info.goal_id.uuid.begin(), info.goal_id.uuid.end(),
                                [](uint8_t value) { return value == 0; });
        if (!zero && !info.stamp.sec && !info.stamp.nanosec) return false;
        auto response = static_cast<action_msgs::srv::CancelGoal::Response *>(item.response.data);
        response->return_code = 1;
        response->goals_canceling.clear();
        item.answer(header);
        return true;
    }
    void unknown_goal(Rpc &item, rmw_request_id_t header)
    {
        item.response.reset();
        if (item.operation == 0x403) {
            auto response = static_cast<action_msgs::srv::CancelGoal::Response *>(item.response.data);
            response->return_code = 2;
            response->goals_canceling.clear();
        } else {
            auto result = static_cast<int8_t *>(item.response.data);
            *result = 0;
        }
        item.answer(header);
    }
    void poll_local_response(Rpc &item)
    {
        rmw_request_id_t header;
        if (!item.take_response(header)) return;
        auto found = remote_calls_.find({&item, header.sequence_number});
        if (found == remote_calls_.end()) return;
        Bytes payload = found->second.id;
        auto body = item.response.serialize();
        if (item.operation == 0x405)
            cache_result(item, found->second.goal, body);
        if (item.operation == 0x401 && !*static_cast<bool *>(item.response.data))
            remove_goal(item, found->second.goal);
        payload.insert(payload.end(), body.begin(), body.end());
        send(found->second.mac, item.operation + 1, payload);
        remote_calls_.erase(found);
    }
    template<class Map>
    void expire(Map &calls)
    {
        for (auto it = calls.begin(); it != calls.end();) {
            if (it->second.deadline <= milliseconds()) {
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                    "Bridge call expired, remote outcome unknown");
                it = calls.erase(it);
            } else ++it;
        }
    }
    void expire_pending()
    {
        for (auto it = pending_.begin(); it != pending_.end();) {
            auto &call = it->second;
            auto targets = destinations(call.rpc->kind, call.rpc->name_hash, call.rpc->type_hash);
            if (call.deadline <= milliseconds() || !targets.count(call.mac)) {
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                    "Call to %s expired, outcome unknown", call.rpc->name.c_str());
                if (link_.cancel_unsent(it->first) && call.rpc->operation == 0x401)
                    remove_goal(*call.rpc, call.goal);
                it = pending_.erase(it);
            } else ++it;
        }
    }
    using Goals = std::map<std::string, Goal>;
    Goals::iterator erase_goal(Goals::iterator it)
    {
        const auto &goal = it->second;
        for (const auto &action : actions_) {
            if (action->remote && action->name_hash == goal.name_hash &&
                action->type_hash == goal.type_hash && action->statuses.erase(goal.uuid))
                publish_status(*action);
        }
        return goals_.erase(it);
    }
    void remove_goal(Rpc &item, const Bytes &uuid)
    {
        auto it = goals_.find(goal_key(item.name_hash, item.type_hash, uuid));
        if (it != goals_.end()) erase_goal(it);
    }
    bool goal_peer_live(const Goal &goal)
    {
        if (goal.remote) return destinations("actions", goal.name_hash, goal.type_hash).count(goal.mac);
        auto peer = peers_.find(goal.mac);
        return peer != peers_.end() && peer->second.expires > milliseconds();
    }
    void expire_goals()
    {
        for (auto it = goals_.begin(); it != goals_.end();) {
            auto &goal = it->second;
            if (goal.result.empty()) {
                if (goal_peer_live(goal)) goal.expires = 0;
                else if (!goal.expires) goal.expires = milliseconds() + recovery_;
            }
            if (goal.expires && goal.expires <= milliseconds()) it = erase_goal(it);
            else ++it;
        }
    }
    void disconnect()
    {
        if (serial_events_) serial_events_->watch(-1);
        if (!offline_) {
            ++disconnect_count_;
            RCLCPP_ERROR(get_logger(), "Serial disconnected (%s), pending outcomes unknown", last_error_.c_str());
        }
        offline_ = true;
        synchronized_ = false;
        peers_.clear();
        pending_.clear();
        deferred_requests_.clear();
        remote_calls_.clear();
        configuration_.clear();
        for (auto it = goals_.begin(); it != goals_.end();) {
            if (it->second.result.empty()) it = erase_goal(it); else ++it;
        }
        for (auto &item : rpcs_)
            if (item->remote) item->expose(item->kind == "actions" && has_goal(*item));
    }
    bool has_goal(Rpc &item)
    {
        return std::any_of(goals_.begin(), goals_.end(), [&](const auto &entry) {
            return entry.second.remote && entry.second.name_hash == item.name_hash &&
                   entry.second.type_hash == item.type_hash;
        });
    }
    bool transport_tick(bool process_io)
    {
        if (paused_) return false;
        try {
            if (offline_) {
                if (milliseconds() < next_reconnect_) return false;
                next_reconnect_ = milliseconds() + 1000;
                link_.reconnect();
                offline_ = false;
            }
            if (process_io) link_.tick();
            else link_.check_timeout();
            return !link_.mac.empty();
        } catch (const std::exception &error) {
            last_error_ = error.what();
            disconnect();
            return false;
        }
    }
    void tick(bool process_io = false)
    {
        try {
            expire_pending();
            mode_tick();
            bool online = transport_tick(process_io);
            // Keep ROS graph/RPC maintenance at its original 10 ms cadence.
            if (milliseconds() < next_maintenance_) return;
            next_maintenance_ = milliseconds() + 10;
            if (online && milliseconds() >= next_graph_) {
                configure();
                next_graph_ = milliseconds() + 250;
            }
            expire(remote_calls_);
            expire_goals();
            if (online) { drain_deferred_requests(); expire_peers(); }
            for (auto &item : rpcs_) {
                if (item->kind != "services") poll_rpc(*item);
                else if (item->remote)
                    availability(*item, destinations(item->kind, item->name_hash, item->type_hash).size());
            }
        } catch (const std::exception &error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000, "%s", error.what());
        }
    }
    rclcpp::Clock diagnostics_clock_{RCL_STEADY_TIME};
    Link link_;
    BootTool boot_tool_;
    std::string esptool_path_, last_error_;
    uint64_t disconnect_count_ = 0;
    Bytes last_mac_;
    uint16_t profile_version_ = 0, radio_payload_limit_ = 0, peer_limit_ = 0;
    bool paused_ = false, bootloader_ = false, synchronized_ = false;
    bool target_bootloader_ = false, tool_done_ = false;
    uint64_t mode_deadline_ = 0, mode_timeout_ = 10000;
    std::shared_ptr<rmw_request_id_t> mode_request_;
    rclcpp::Service<SetBootloader>::SharedPtr mode_service_;
    rclcpp::Service<ConnectionState>::SharedPtr state_service_;
    uint16_t scope_;
    uint8_t channel_;
    uint32_t session_, sequence_ = 0;
    uint64_t retention_, recovery_;
    Goals goals_;
    std::vector<std::shared_ptr<Action>> actions_;
    double timeout_, discovery_timeout_;
    uint64_t tx_topic_messages_ = 0;
    uint64_t next_maintenance_ = 0;
    uint64_t next_graph_ = 0;
    uint64_t next_reconnect_ = 0;
    bool offline_ = false;

    std::vector<std::shared_ptr<Topic>> topics_;
    std::vector<std::unique_ptr<Rpc>> rpcs_;
    std::map<Bytes, Peer> peers_;
    std::map<Bytes, Pending> pending_;
    std::deque<DeferredRequest> deferred_requests_;
    std::map<std::pair<Rpc *, int64_t>, RemoteCall> remote_calls_;
    Bytes configuration_;
    std::shared_ptr<SerialEvents> serial_events_;
    std::shared_ptr<ServiceEvents> service_events_;
    std::shared_ptr<rclcpp::ParameterEventHandler> parameter_events_;
    rclcpp::ParameterCallbackHandle::SharedPtr maintenance_parameter_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}

namespace {
volatile std::sig_atomic_t stop_requested = 0;
void stop(int) { stop_requested = 1; }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    int status = 0;
    try {
        auto node = std::make_shared<host::Driver>();
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        while (!stop_requested) executor.spin_once(std::chrono::milliseconds(10));
        executor.remove_node(node);
    } catch (const std::exception &error) {
        std::cerr << error.what() << std::endl;
        status = 1;
    }
    rclcpp::shutdown();
    return status;
}
