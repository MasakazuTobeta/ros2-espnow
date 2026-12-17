#include "link.hpp"
#include "../../esp_now/common/discovery.hpp"
#include "serial_events.hpp"
#include "rpc_events.hpp"
#include "boot_tool.hpp"
#include "transport_services.hpp"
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
#include <optional>
#include <utility>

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
struct TopicPublisher {
    EndpointId endpoint;
    rclcpp::GenericPublisher::SharedPtr publisher;
};
// Read-only NCP observations for ROS availability and exchange correlation.
using RouteKey = std::pair<bool, EndpointId>;  // Action flag and endpoint
using GoalKey = std::pair<EndpointId, Bytes>;
struct RemoteView {
    uint64_t expires = 0;
    uint32_t handle = 0;
    std::map<RouteKey, uint64_t> routes;
    bool serves(const RouteKey &key, uint64_t now) const
    {
        auto it = routes.find(key);
        return handle && it != routes.end() && it->second > now;
    }
};
struct Goal {
    Bytes mac;
    bool remote;
    uint64_t expires = 0;
    Bytes result;
    std::optional<int8_t> sent_status{};
    std::optional<action_msgs::msg::GoalStatus> pending_status{};
    bool accepted = false;
};
using StatusArray = action_msgs::msg::GoalStatusArray;
struct Action {
    Action(EndpointId id, const std::string &type)
        : endpoint(id), library(type), feedback(library, "_FeedbackMessage") {}
    EndpointId endpoint;
    TypeLibrary library;
    Message feedback;
    rclcpp::GenericPublisher::SharedPtr publisher;
    rclcpp::Publisher<StatusArray>::SharedPtr status_publisher;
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

class Driver : public rclcpp::Node {
public:
    Driver() : Node("espnow_driver"),
               link_(declare_parameter<std::string>("port", "/dev/ttyACM0"))
    {
        timeout_ = declare_parameter<double>("response_timeout_sec", 10.0) * 1000;
        discovery_timeout_ = declare_parameter<double>("discovery_timeout_sec", 5.0) * 1000;
        if (!std::isfinite(timeout_) || !std::isfinite(discovery_timeout_) ||
            timeout_ <= 0 || discovery_timeout_ < 1 || discovery_timeout_ > UINT32_MAX)
            throw std::runtime_error("Timeout must be positive; discovery lease must fit u32 milliseconds");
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
        transport_services_ = std::make_unique<TransportServices>(*this, link_, [this] { return identified_; });
        setup_radio_rate();
        link_.property_received = [this](uint32_t property, bridge::ByteView value) { property_received(property, value); };
        link_.pressure = [this](size_t used, size_t capacity) {
            RCLCPP_WARN(get_logger(), "USB send queue occupancy high (%zu/%zu commands)", used, capacity);
        };
        serial_events_ = std::make_shared<SerialEvents>([this]() { tick(true); });
        get_node_waitables_interface()->add_waitable(serial_events_, nullptr);
        link_.watch = [events = serial_events_](int descriptor) { events->watch(descriptor); };
        link_.blocked = [events = serial_events_](bool writing) { events->writing(writing); };
        serial_events_->watch(link_.descriptor());
        link_.command(2, bridge::info_property);
        setup_rpc_events();
        setup_maintenance_timer();
    }
private:
    void synchronize_link(bridge::ByteView value)
    {
        bridge::Reader info(value);
        const auto version = info.number(2);
        if (version != 1) throw std::runtime_error("Unsupported profile");
        auto mac = info.take(6);
        const auto limit = info.number(2);
        peer_limit_ = info.number(2);
        profile_version_ = version;
        last_mac_ = std::move(mac);
        radio_payload_limit_ = limit;
        identified_ = true;
        synchronized_ = false;
        routed_supported_ = false;
        views_.clear();
        link_.command(3, bridge::routes_property, {}, [this](unsigned status, bridge::ByteView) {
            if (status) RCLCPP_ERROR(get_logger(), "NCP route purge rejected; upgrade firmware");
        });
        link_.command(2, bridge::routed_property, {}, [this](unsigned status, bridge::ByteView value) {
            routed_supported_ = !status && value.size() == 1 && value.front() == bridge::routed_encoding_version;
            if (!status && !routed_supported_)
                RCLCPP_ERROR(get_logger(), "Routed encoding %u is unsupported (expected %u)",
                    value.empty() ? 0u : unsigned(value.front()), unsigned(bridge::routed_encoding_version));
        });
        Bytes discovery;
        bridge::number(discovery, uint32_t(discovery_timeout_), 4);
        discovery.push_back(1);
        link_.command(3, bridge::discovery_property, discovery, [this](unsigned status, bridge::ByteView) {
            if (status) RCLCPP_ERROR(get_logger(), "ESP discovery configuration rejected; upgrade firmware");
        });
        configuration_.clear();
        rate_applied_ = 0;
        rate_pending_ = false;
        request_radio_rate(true);
    }

    void setup_radio_rate()
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.description = "Common broadcast/unicast PHY rate in kbps";
        descriptor.additional_constraints = "250,500 (LR),1000,2000,5500,6000,9000,11000,12000,18000,24000";
        rate_requested_ = declare_parameter<int64_t>("phy_rate_kbps", 1000, descriptor);
        if (!bridge::valid_phy_rate(rate_requested_)) throw std::runtime_error("Invalid phy_rate_kbps");
        rate_validator_ = add_on_set_parameters_callback([](const auto &parameters) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            for (const auto &parameter : parameters) {
                if (parameter.get_name() != "phy_rate_kbps") continue;
                if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER ||
                    !bridge::valid_phy_rate(parameter.as_int())) {
                    result.successful = false;
                    result.reason = "phy_rate_kbps must be one of the documented discrete integer rates";
                }
            }
            return result;
        });
    }
    void request_radio_rate(bool force = false)
    {
        auto requested = get_parameter("phy_rate_kbps").as_int();
        if (!force && requested == rate_requested_) return;
        rate_requested_ = requested;
        rate_error_.clear();
        rate_retry_ = 0;
        rate_deadline_ = milliseconds() + 5000;
        maintain_radio_rate();
    }
    void maintain_radio_rate()
    {
        if (rate_pending_ || rate_applied_ == rate_requested_ || !rate_error_.empty()) return;
        if (!identified_ || milliseconds() < rate_retry_) return;
        if (milliseconds() >= rate_deadline_) { rate_error_ = "Radio rate application timed out"; return; }
        Bytes value;
        bridge::number(value, rate_requested_, 4);
        const auto requested = rate_requested_;
        link_.command(3, bridge::rate_property, value,
            [this, requested](unsigned status, bridge::ByteView) { radio_rate_completed(requested, status); }, {}, rate_deadline_);
        rate_pending_ = true;
    }
    void radio_rate_completed(uint32_t requested, unsigned status)
    {
        rate_pending_ = false;
        if (!status) rate_applied_ = requested;
        if (requested != rate_requested_) { rate_retry_ = 0; return; }
        if (!status) {
            rate_error_.clear();
            configure();
        } else if (status == 12) rate_retry_ = milliseconds() + 50;
        else {
            rate_error_ = "ESP rejected PHY rate (status " + std::to_string(status) + "); upgrade firmware if unsupported";
            RCLCPP_ERROR(get_logger(), "%s", rate_error_.c_str());
        }
    }
    using SetBootloader = std_srvs::srv::SetBool;
    using ConnectionState = std_srvs::srv::Trigger;
    void setup_rpc_events()
    {
        rpc_events_ = std::make_shared<RpcEvents>(rpcs_,
            [this](Rpc &rpc) { rpc_ready(rpc); });
        for (auto &rpc : rpcs_) {
            rpc->topology_changed = [events = std::weak_ptr<RpcEvents>(rpc_events_)] {
                if (auto current = events.lock()) current->changed();
            };
        }
        get_node_waitables_interface()->add_waitable(rpc_events_, nullptr);
    }
    void rpc_ready(Rpc &rpc)
    {
        try {
            expire_pending();
            expire_remote_calls();
            if (rpc.is_action()) expire_goals();
            const auto targets = rpc.remote ? update_availability(rpc) : 0;
            rmw_request_id_t header;
            if (!rpc.take(header)) return;
            if (rpc.remote) handle_local_request(rpc, header, targets);
            else handle_local_response(rpc, header.sequence_number);
        } catch (const std::exception &error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                                 "RPC readiness: %s", error.what());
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
        rate_parameter_ = parameter_events_->add_parameter_callback("phy_rate_kbps",
            [this](const rclcpp::Parameter &) { request_radio_rate(); });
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
    static std::string mac_text(bridge::ByteView address)
    {
        std::ostringstream mac;
        for (auto byte : address) {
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
        using Json = nlohmann::json;
        const Json state = {
            {"port", link_.path()},
            {"port_available", available},
            {"connected", connected},
            {"disconnect_count", disconnect_count_},
            {"switching", bool(mode_request_)},
            {"mode", current_mode(available)},
            {"bootloader", available && (bootloader_ || connected) ? Json(bootloader_) : Json(nullptr)},
            {"mac", mac_text(bridge::bytes_view(last_mac_))},
            {"info_cached", !connected},
            {"profile_version", profile_version_},
            {"radio_payload_limit", radio_payload_limit_},
            {"peer_limit", peer_limit_},
            {"tx_queue_depth", link_.queued_commands()},
            {"tx_queue_capacity", Link::queue_capacity},
            {"tx_inflight", link_.in_flight()},
            {"tx_topic_messages", tx_topic_messages_},
            {"routed_sends_supported", routed_supported_},
            {"requested_phy_rate_kbps", get_parameter("phy_rate_kbps").as_int()},
            {"applied_phy_rate_kbps", rate_applied_ ? Json(rate_applied_) : Json(nullptr)},
            {"phy_rate_pending", rate_pending_},
            {"phy_rate_error", rate_error_},
            {"last_error", last_error_},
        };
        response.message = state.dump(-1, ' ', false, Json::error_handler_t::replace);
        response.success = true;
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
        pause_link();
        last_error_.clear();
        try { boot_tool_.start(esptool_path_, link_.path(), bootloader); }
        catch (const std::exception &error) { finish_mode(false, error.what()); }
    }
    void pause_link()
    {
        disconnect();
        link_.suspend();
        paused_ = true;
        bootloader_ = false;
    }
    void finish_mode(bool success, const std::string &message)
    {
        if (!success) {
            boot_tool_.cancel();
            pause_link();
            last_error_ = message;
        }
        mode_response(std::exchange(mode_request_, {}), success, message);
    }
    void mode_tick()
    {
        if (!mode_request_) return;
        if (milliseconds() >= mode_deadline_)
            return finish_mode(false, "Mode switch timed out; device mode is unknown");
        if (!paused_) {
            if (synchronized_) finish_mode(true, "Application connected and configuration restored");
            return;
        }
        try {
            auto result = boot_tool_.poll();
            if (!result) return;
            if (*result) return finish_mode(false, "esptool failed with exit code " + std::to_string(*result));
            if (target_bootloader_) {
                bootloader_ = true;
                return finish_mode(true, "ROM bootloader responded; serial forwarding paused");
            }
            paused_ = false;
            next_reconnect_ = 0;
        } catch (const std::exception &error) { finish_mode(false, error.what()); }
    }
    void load(const YAML::Node &config)
    {
        config::validate(config, get_name(), get_namespace());
        for (const auto &entry : config["topics"]) add_topic(entry);
        for (const auto &entry : config["services"]) add_rpc(entry, false);
        for (const auto &entry : config["actions"]) add_rpc(entry, true);
    }
    rclcpp::GenericSubscription::SharedPtr filtered_subscription(
        const std::string &name, const std::string &type, const rclcpp::QoS &quality,
        std::function<void(const rclcpp::SerializedMessage &, const rclcpp::MessageInfo &)> callback)
    {
        auto library = rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp");
        auto unused = [](std::shared_ptr<rclcpp::SerializedMessage>) {};
#if RCLCPP_VERSION_MAJOR >= 28
        rclcpp::AnySubscriptionCallback<rclcpp::SerializedMessage> dispatch;
        dispatch.set(unused);
#else
        auto dispatch = unused;
#endif
        auto sub = std::make_shared<FilteredSubscription>(
            get_node_base_interface().get(), library, name, type, quality, dispatch,
            rclcpp::SubscriptionOptions());
        sub->accepted = std::move(callback);
        sub->reject = [this](const rclcpp::MessageInfo &info) {
            for (const auto &topic : publishers_) {
                bool equal = false;
                auto gid = topic.publisher->get_gid();
                auto result = rmw_compare_gids_equal(
                    &gid, &info.get_rmw_message_info().publisher_gid, &equal);
                if (result == RMW_RET_OK && equal) return true;
            }
            return false;
        };
        get_node_topics_interface()->add_subscription(sub, nullptr);
        return sub;
    }
    static uint32_t lifespan_ms(const rclcpp::QoS &quality)
    {
        const auto &duration = quality.get_rmw_qos_profile().lifespan;
        return duration.sec * 1000 + duration.nsec / 1000000;
    }
    void add_topic(const YAML::Node &entry)
    {
        const auto name = entry["name"].as<std::string>();
        const auto type = entry["type"].as<std::string>();
        const auto quality = config::qos(entry, "qos", true);
        const auto endpoint = endpoint_id(hash(name), hash(type));
        for (const auto &direction : entry["directions"]) {
            const auto text = direction.as<std::string>();
            if (text == "rx") {
                publishers_.push_back({endpoint, create_generic_publisher(name, type, quality)});
            } else if (text == "tx") {
                subscriptions_.push_back(filtered_subscription(name, type, quality,
                    [this, endpoint, lifespan = lifespan_ms(quality)](
                        const rclcpp::SerializedMessage &message, const rclcpp::MessageInfo &info) {
                        ++tx_topic_messages_;
                        send_sample(bridge::acknowledged_topic_code, endpoint, message, lifespan, info);
                    }));
            } else throw std::runtime_error("Invalid direction");
        }
    }
    void add_rpc(const YAML::Node &entry, bool is_action)
    {
        const auto name = entry["name"].as<std::string>();
        const auto type = entry["type"].as<std::string>();
        const bool remote = entry["role"].as<std::string>() == "client";
        const auto quality = config::qos(entry).get_rmw_qos_profile();
        const auto endpoint = endpoint_id(hash(name), hash(type));
        auto add = [&](const std::string &path, const std::string &service, uint16_t operation) {
            auto item = std::make_unique<Rpc>(get_node_base_interface()->get_rcl_node_handle(),
                                              path, service, remote, quality);
            item->endpoint = endpoint;
            item->operation = operation;
            rpcs_.push_back(std::move(item));
        };
        if (!is_action) return add(name, type, bridge::service_request);
        const auto prefix = name + "/_action/";
        add(prefix + "send_goal", type + "_SendGoal", bridge::send_goal_request);
        add(prefix + "cancel_goal", "action_msgs/srv/CancelGoal", bridge::cancel_goal_request);
        add(prefix + "get_result", type + "_GetResult", bridge::get_result_request);
        setup_updates(prefix, type, remote, std::make_shared<Action>(endpoint, type),
                      config::qos(entry, "feedback_qos", true));
    }
    void setup_updates(const std::string &prefix, const std::string &type, bool remote,
                       const std::shared_ptr<Action> &action, const rclcpp::QoS &quality)
    {
        const auto feedback = prefix + "feedback", status = prefix + "status";
        const auto message_type = type + "_FeedbackMessage";
        const auto status_qos = rclcpp::QoS(1).transient_local();
        if (remote) {
            action->publisher = create_generic_publisher(feedback, message_type, quality);
            action->status_publisher = create_publisher<StatusArray>(status, status_qos);
            remote_actions_.push_back(action);
            return;
        }
        subscriptions_.push_back(filtered_subscription(feedback, message_type, quality,
            [this, action, lifespan = lifespan_ms(quality)](
                const rclcpp::SerializedMessage &message, const rclcpp::MessageInfo &info) {
                action->feedback.deserialize(message);
                if (auto goal = server_goal(*action, action->feedback.uuid()))
                    send_sample(bridge::acknowledged_feedback_code, action->endpoint,
                                message, lifespan, info, goal->mac);
            }));
        subscriptions_.push_back(create_subscription<StatusArray>(status, status_qos,
            [this, action](StatusArray::SharedPtr updates) {
                for (const auto &goal : updates->status_list) send_status(*action, goal);
            }));
    }
    Goal *server_goal(const Action &action, const Bytes &uuid)
    {
        auto found = goals_.find(GoalKey{action.endpoint, uuid});
        return found != goals_.end() && !found->second.remote ? &found->second : nullptr;
    }
    void send_status(Action &action, const action_msgs::msg::GoalStatus &status)
    {
        const auto &id = status.goal_info.goal_id.uuid;
        auto goal = server_goal(action, Bytes(id.begin(), id.end()));
        if (!goal) return;
        if (!goal->accepted) goal->pending_status = status;
        else forward_status(action.endpoint, *goal, status);
    }
    void forward_status(EndpointId endpoint, Goal &goal, const action_msgs::msg::GoalStatus &status)
    {
        if (goal.sent_status == status.status) return;
        rclcpp::SerializedMessage serialized;
        rclcpp::Serialization<action_msgs::msg::GoalStatus> codec;
        codec.serialize_message(&status, &serialized);
        if (send_stream(bridge::status_code, endpoint, serialized, goal.mac))
            goal.sent_status = status.status;
    }
    void publish_action_update(const bridge::RadioFrame &frame, EndpointId endpoint,
                               const rclcpp::SerializedMessage &message)
    {
        for (auto &action : remote_actions_) {
            if (action->endpoint != endpoint) continue;
            if (frame.function == bridge::status_code) status_received(*action, frame.source, message);
            else feedback_received(*action, frame.source, message);
        }
    }
    bool owns_goal(Action &action, const Bytes &mac, const Bytes &uuid)
    {
        auto goal = goals_.find(GoalKey{action.endpoint, uuid});
        return goal != goals_.end() && goal->second.mac == mac;
    }
    void feedback_received(Action &action, const Bytes &mac, const rclcpp::SerializedMessage &message)
    {
        action.feedback.deserialize(message);
        if (!owns_goal(action, mac, action.feedback.uuid())) return;
        action.publisher->publish(message);
    }
    void status_received(Action &action, const Bytes &mac, const rclcpp::SerializedMessage &message)
    {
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
        StatusArray array;
        for (const auto &item : action.statuses) array.status_list.push_back(item.second);
        action.status_publisher->publish(array);
    }
    size_t server_count(const RouteKey &key) const
    {
        const auto now = milliseconds();
        return std::count_if(views_.begin(), views_.end(),
            [&](const auto &entry) { return entry.second.serves(key, now); });
    }
    bool serves(const Bytes &mac, const RouteKey &key) const
    {
        auto peer = views_.find(mac);
        return peer != views_.end() && peer->second.serves(key, milliseconds());
    }
    void descriptor(Bytes &config, uint8_t kind, EndpointId endpoint)
    {
        config.push_back(kind);
        // Spinel encodes each hash separately in little-endian order.
        bridge::number(config, endpoint >> 32, 4);
        bridge::number(config, uint32_t(endpoint), 4);
    }
    Bytes advertisement_configuration()
    {
        Bytes config{1, channel_};
        bridge::number(config, scope_, 2);
        for (const auto &topic : publishers_)
            descriptor(config, 0, topic.endpoint);
        for (const auto &item : rpcs_)
            if (!item->remote && bridge::initial_request(item->operation) && item->available())
                descriptor(config, item->is_action() ? 2 : 1, item->endpoint);
        return config;
    }
    void configure()
    {
        if (rate_applied_ != rate_requested_) return;
        auto config = advertisement_configuration();
        if (config == configuration_) return;
        configuration_ = config;
        link_.command(3, bridge::advertise_property, std::move(config), [this](unsigned status, bridge::ByteView) {
            if (status) throw std::runtime_error("Advertisement configuration rejected");
            synchronized_ = true;
            last_error_.clear();
        });
    }
    bool send_payload(const Bytes &mac, uint16_t operation, bridge::ByteView prefix,
                      bridge::ByteView body, const Bytes &request_id = {}, uint64_t deadline = 0,
                      uint8_t retry_ms = 0)
    {
        if (!identified_ || rate_applied_ != get_parameter("phy_rate_kbps").as_int())
            return false;
        const auto size = bridge::radio_envelope_size + prefix.size() + body.size();
        if (size > bridge::radio_frame_limit) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                "Oversized frame (%zu bytes, limit %zu)", size, bridge::radio_frame_limit);
            return false;
        }
        const bool discover = bridge::topic_data_code(operation) || (mac.empty() && bridge::initial_request(operation));
        const auto handle = discover ? 0 : peer_handle(mac);
        if (!discover && !handle) return false;
        return enqueue_routed(handle, operation, size, prefix, body, request_id, deadline, retry_ms);
    }
    bool send_stream(uint16_t operation, EndpointId endpoint,
                     const rclcpp::SerializedMessage &message, const Bytes &peer = {},
                     uint64_t deadline = 0, uint8_t retry_ms = 0)
    {
        auto prefix = bridge::acknowledged_sample(operation) ? next_id() : Bytes{};
        prefix.reserve(prefix.size() + 8);
        bridge::number(prefix, endpoint, 8, true);
        return send_payload(peer, operation, bridge::bytes_view(prefix),
                            serialized_view(message), {}, deadline, retry_ms);
    }
    void send_sample(uint16_t operation, EndpointId endpoint,
                     const rclcpp::SerializedMessage &message, uint32_t lifespan,
                     const rclcpp::MessageInfo &info, const Bytes &peer = {})
    {
        uint64_t deadline = 0;
        uint8_t retry_ms = 0;
        if (lifespan) {
            const auto source_ns = info.get_rmw_message_info().source_timestamp;
            const auto wall_now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            const auto age = source_ns > 0 && source_ns < wall_now
                ? (uint64_t(wall_now - source_ns) + 999999) / 1000000 : 0;
            if (age >= lifespan) return;
            deadline = milliseconds() + lifespan - age;
            retry_ms = std::clamp<uint32_t>(lifespan / 4, 1, bridge::default_topic_retry_ms);
        }
        send_stream(operation, endpoint, message, peer, deadline, retry_ms);
    }
    bool enqueue_routed(uint32_t handle, uint16_t operation, size_t size, bridge::ByteView prefix,
                        bridge::ByteView body, const Bytes &request_id, uint64_t deadline,
                        uint8_t retry_ms = 0)
    {
        if (!routed_supported_) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                "ESP-owned routing requires updated firmware/UDP-NOW");
            return false;
        }
        if (link_.full()) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000, "Dropping frame: USB queue full");
            return false;
        }
        Bytes value;
        value.reserve(6 + size);
        bridge::number(value, handle, 4);
        bridge::number(value, size, 2);
        bridge::append_radio_frame(value, scope_, operation, last_mac_, prefix, body);
        link_.command(3, bridge::routed_property, std::move(value), [this](unsigned status, bridge::ByteView) {
            if (status)
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                    "Radio submission failed (status %u)", status);
        }, request_id, deadline, retry_ms);
        return true;
    }
    void advertise_received(const bridge::RadioFrame &frame, uint32_t handle)
    {
        const auto endpoints = bridge::parse_descriptors(frame.payload);
        auto &peer = observe_peer(frame.source, handle);
        for (const auto &entry : endpoints)
            if (entry.kind != 0)
                peer.routes[{entry.kind == 2, endpoint_id(entry.name, entry.type)}] = peer.expires;
    }
    bool peer_busy(const Bytes &mac) const
    {
        const auto matches = [&](const auto &entry) { return entry.second.mac == mac; };
        return std::any_of(pending_.begin(), pending_.end(), matches) ||
               std::any_of(remote_calls_.begin(), remote_calls_.end(), matches) ||
               std::any_of(goals_.begin(), goals_.end(), [&](const auto &entry) {
                   return entry.second.result.empty() && matches(entry);
               });
    }
    void expire_views()
    {
        const auto now = milliseconds();
        bridge::erase_entries(views_, [&](auto &entry) {
            auto &peer = entry.second;
            if (peer.handle && peer.expires <= now && !peer_busy(entry.first)) return true;
            bridge::erase_entries(peer.routes, [now](const auto &route) { return route.second <= now; });
            return false;
        });
    }
    void property_received(uint32_t property, bridge::ByteView value)
    {
        if (property == bridge::info_property) return synchronize_link(value);
        try {
            if (property == bridge::routed_property) {
                bridge::Reader reader(value);
                auto handle = reader.number(4);
                receive_routed(reader, handle);
            } else if (property == bridge::selected_property) selected(value);
            else if (property == bridge::expired_property) context_expired(value);
            else if (property == bridge::timeout_property) radio_ack_timeout(value);
        } catch (const std::exception &error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                "Discarding invalid NCP notification: %s", error.what());
        }
    }
    void radio_ack_timeout(bridge::ByteView value)
    {
        bridge::Reader reader(value);
        const auto destination = reader.take_view(6);
        const auto id = reader.number(8, true);
        const auto kind = reader.number(1);
        if (kind > 1 || reader.remaining()) throw std::out_of_range("Radio ACK timeout notification");
        RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
            "Radio ACK timeout for %s %016llx to %s", kind ? "response" : "request",
            static_cast<unsigned long long>(id), mac_text(destination).c_str());
    }
    RemoteView &observe_peer(const Bytes &mac, uint32_t handle)
    {
        auto &view = views_[mac];
        view.handle = handle;
        view.expires = milliseconds() + discovery_timeout_;
        return view;
    }
    void selected(bridge::ByteView value)
    {
        bridge::Reader reader(value);
        auto id = reader.take(8);
        auto mac = reader.take(6);
        auto handle = reader.number(4);
        auto operation = reader.number(2);
        if (!handle || reader.remaining()) throw std::out_of_range("Selected route context");
        auto found = pending_.find(id);
        if (found == pending_.end() || found->second.rpc->operation != operation) return;
        auto &call = found->second;
        auto &peer = observe_peer(mac, handle);
        call.mac = mac;
        auto key = call.rpc->route();
        for (auto &entry : views_) entry.second.routes.erase(key);
        peer.routes[key] = peer.expires;
        if (operation == bridge::send_goal_request)
            goals_.at(GoalKey{call.rpc->endpoint, call.goal}).mac = mac;
    }
    void context_expired(bridge::ByteView value)
    {
        bridge::Reader reader(value);
        auto handle = reader.number(4);
        auto mac = reader.take(6);
        if (reader.remaining()) throw std::out_of_range("Expired route context");
        auto view = views_.find(mac);
        if (view != views_.end() && view->second.handle == handle) views_.erase(view);
    }
    uint32_t peer_handle(const Bytes &mac) const
    {
        auto view = views_.find(mac);
        return view == views_.end() ? 0 : view->second.handle;
    }
    void receive_routed(bridge::Reader &reader, uint32_t handle)
    {
        if (!synchronized_ || !routed_supported_ || !handle) return;
        auto source = reader.take(6);
        reader.take_view(7);
        auto frame = bridge::parse_radio(reader.take_view(reader.number(2)));
        if (frame.scope != scope_ || source != frame.source) return;
        if (frame.function == bridge::advertisement_code) return advertise_received(frame, handle);
        observe_peer(source, handle);
        dispatch_frame(frame);
    }
    void dispatch_frame(const bridge::RadioFrame &frame)
    {
        const auto code = frame.function;
        if (bridge::request_code(code)) request_received(frame);
        else if (bridge::response_code(code)) response_received(frame);
        else if (bridge::topic_data_code(code) || code == bridge::feedback_code ||
                 code == bridge::acknowledged_feedback_code || code == bridge::status_code)
            stream_received(frame);
    }
    void stream_received(const bridge::RadioFrame &frame)
    {
        bridge::Reader reader(frame.payload);
        if (bridge::acknowledged_sample(frame.function)) reader.take_view(8);
        const auto endpoint = reader.number(8, true);
        auto message = serialized_message(reader.take_view(reader.remaining()));
        if (!bridge::topic_data_code(frame.function)) {
            publish_action_update(frame, endpoint, message);
            return;
        }
        for (const auto &topic : publishers_)
            if (topic.endpoint == endpoint)
                topic.publisher->publish(message);
    }
    void request_received(const bridge::RadioFrame &frame)
    {
        bridge::Reader reader(frame.payload);
        auto id = reader.take(8);
        const auto endpoint = reader.number(8, true);
        auto body = reader.take_view(reader.remaining());
        for (auto &item : rpcs_) {
            if (item->remote || item->operation != frame.function || item->endpoint != endpoint) continue;
            if (remote_calls_.size() >= 100) {
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000, "Remote call table full");
                return;
            }
            item->request.deserialize(serialized_message(body));
            accept_request(*item, frame.source, id);
        }
    }
    void accept_request(Rpc &item, const Bytes &mac, const Bytes &id)
    {
        Bytes uuid = item.is_action() ? item.request.uuid() : Bytes{};
        const bool is_send_goal = item.operation == bridge::send_goal_request;
        auto key = is_send_goal ? GoalKey{item.endpoint, uuid} : GoalKey{};
        if (is_send_goal && goals_.count(key)) {
            item.response.reset();
            send_response(mac, item, id, item.response.serialize());
            return;
        }
        auto sequence = item.call();
        if (is_send_goal)
            goals_[std::move(key)] = {mac, false, 0, {}};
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
        auto body = reader.take_view(reader.remaining());
        call.rpc->response.deserialize(serialized_message(body));
        if (call.rpc->operation == bridge::get_result_request && !call.goal.empty())
            cache_result(*call.rpc, call.goal, body);
        if (call.rpc->operation == bridge::send_goal_request &&
            !*static_cast<bool *>(call.rpc->response.data))
            remove_goal(*call.rpc, call.goal);
        call.rpc->answer(call.header);
        pending_.erase(found);
    }
    void cache_result(Rpc &item, const Bytes &uuid, bridge::ByteView body)
    {
        auto found = goals_.find(GoalKey{item.endpoint, uuid});
        if (found == goals_.end() || !found->second.result.empty()) return;
        auto status = *static_cast<int8_t *>(item.response.data);
        if (status < 4 || status > 6) return;
        found->second.result.assign(body.begin(), body.end());
        found->second.expires = milliseconds() + retention_;
    }
    Bytes next_id()
    {
        Bytes id;
        id.reserve(16);
        bridge::number(id, session_, 4, true);
        bridge::number(id, sequence_++, 4, true);
        if (!sequence_) session_ = std::random_device{}();
        return id;
    }
    void handle_local_request(Rpc &item, rmw_request_id_t header, size_t targets)
    {
        if (!item.is_action()) {
            if (targets == 1) forward_request(item, header, {}, {});
            return;
        }
        auto uuid = item.request.uuid();
        Bytes mac;
        if (action_request(item, header, uuid, mac, targets)) forward_request(item, header, uuid, mac);
    }
    size_t update_availability(Rpc &item)
    {
        const auto count = server_count(item.route());
        if (count > 1 && !item.conflict)
            RCLCPP_ERROR(get_logger(), "Multiple remote servers for %s", item.name.c_str());
        item.conflict = count > 1;
        bool has_pending = std::any_of(pending_.begin(), pending_.end(),
            [&](const auto &entry) { return entry.second.rpc == &item; });
        item.expose(count == 1 || has_pending || has_goal(item));
        return count;
    }
    void forward_request(Rpc &item, rmw_request_id_t header, const Bytes &uuid, const Bytes &mac)
    {
        if (pending_.size() >= 100) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000, "Pending call table full");
            return;
        }
        auto payload = next_id();
        Bytes id = payload;
        bridge::number(payload, item.endpoint, 8, true);
        auto body = item.request.serialize();
        auto deadline = milliseconds() + uint64_t(timeout_);
        if (send_payload(mac, item.operation, bridge::bytes_view(payload), serialized_view(body),
                         id, deadline)) {
            pending_[id] = {&item, header, mac, deadline, uuid};
            if (item.operation == bridge::send_goal_request)
                goals_[{item.endpoint, uuid}] = {mac, true, 0, {}};
        }
    }
    bool action_request(Rpc &item, rmw_request_id_t header, const Bytes &uuid, Bytes &mac, size_t targets)
    {
        auto key = GoalKey{item.endpoint, uuid};
        if (item.operation == bridge::send_goal_request) {
            if (targets == 1 && goals_.size() < 1000 && !goals_.count(key)) return true;
            return reject_action(item, header);
        }
        if (item.operation == bridge::cancel_goal_request && invalid_cancel(item))
            return reject_action(item, header, Cancel::Response::ERROR_REJECTED);
        auto found = goals_.find(key);
        if (found == goals_.end()) return reject_action(item, header, Cancel::Response::ERROR_UNKNOWN_GOAL_ID);
        if (item.operation == bridge::get_result_request && !found->second.result.empty()) {
            item.response.deserialize(serialized_message(bridge::bytes_view(found->second.result)));
            item.answer(header);
            return false;
        }
        mac = found->second.mac;
        return serves(mac, item.route());
    }
    using Cancel = action_msgs::srv::CancelGoal;
    static bool invalid_cancel(const Rpc &item)
    {
        const auto &info = static_cast<const Cancel::Request *>(item.request.data)->goal_info;
        return info.stamp.sec || info.stamp.nanosec ||
               std::all_of(info.goal_id.uuid.begin(), info.goal_id.uuid.end(), [](uint8_t byte) { return !byte; });
    }
    static bool reject_action(Rpc &item, rmw_request_id_t header, int8_t code = 0)
    {
        // Default responses reject SendGoal and report UNKNOWN for GetResult.
        item.response.reset();
        if (item.operation == bridge::cancel_goal_request)
            static_cast<Cancel::Response *>(item.response.data)->return_code = code;
        item.answer(header);
        return false;
    }
    void handle_local_response(Rpc &item, int64_t sequence)
    {
        auto found = remote_calls_.find({&item, sequence});
        if (found == remote_calls_.end()) return;
        auto body = item.response.serialize();
        if (item.operation == bridge::get_result_request)
            cache_result(item, found->second.goal, serialized_view(body));
        auto sent = send_response(found->second.mac, item, found->second.id, body);
        if (item.operation == bridge::send_goal_request)
            complete_server_goal(item, found->second.goal, sent);
        remote_calls_.erase(found);
    }
    void complete_server_goal(Rpc &item, const Bytes &uuid, bool sent)
    {
        if (!*static_cast<bool *>(item.response.data)) {
            remove_goal(item, uuid);
            return;
        }
        auto found = goals_.find(GoalKey{item.endpoint, uuid});
        if (found == goals_.end()) return;
        auto &goal = found->second;
        goal.accepted = true;
        if (sent && goal.pending_status) forward_status(item.endpoint, goal, *goal.pending_status);
        goal.pending_status.reset();
    }
    bool send_response(const Bytes &mac, const Rpc &item, const Bytes &id, const rclcpp::SerializedMessage &body)
    {
        return send_payload(mac, item.operation + 1, bridge::bytes_view(id), serialized_view(body));
    }
    void expire_remote_calls()
    {
        const auto now = milliseconds();
        bridge::erase_entries(remote_calls_, [&](const auto &entry) {
            if (entry.second.deadline > now) return false;
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                "Bridge call expired, remote outcome unknown");
            return true;
        });
    }
    void expire_pending()
    {
        const auto now = milliseconds();
        bridge::erase_entries(pending_, [&](const auto &entry) {
            const auto &call = entry.second;
            if (call.deadline > now && (call.mac.empty() || peer_handle(call.mac))) return false;
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                "Call to %s expired, outcome unknown", call.rpc->name.c_str());
            if (link_.cancel_unsent(entry.first) && call.rpc->operation == bridge::send_goal_request)
                remove_goal(*call.rpc, call.goal);
            return true;
        });
    }
    using Goals = std::map<GoalKey, Goal>;
    Goals::iterator erase_goal(Goals::iterator it)
    {
        const auto &[endpoint, uuid] = it->first;
        for (const auto &action : remote_actions_) {
            if (action->endpoint == endpoint && action->statuses.erase(uuid))
                publish_status(*action);
        }
        return goals_.erase(it);
    }
    void remove_goal(Rpc &item, const Bytes &uuid)
    {
        auto it = goals_.find(GoalKey{item.endpoint, uuid});
        if (it != goals_.end()) erase_goal(it);
    }
    bool goal_peer_live(EndpointId endpoint, const Goal &goal)
    {
        if (goal.remote) return serves(goal.mac, {true, endpoint});
        auto peer = views_.find(goal.mac);
        return peer != views_.end() && peer->second.expires > milliseconds();
    }
    void expire_goals()
    {
        for (auto it = goals_.begin(); it != goals_.end();) {
            auto &goal = it->second;
            if (goal.result.empty()) {
                if (goal_peer_live(it->first.first, goal)) goal.expires = 0;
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
        identified_ = false;
        transport_services_->disconnected();
        synchronized_ = false;
        rate_applied_ = 0;
        rate_pending_ = false;
        views_.clear();
        pending_.clear();
        remote_calls_.clear();
        configuration_.clear();
        for (auto it = goals_.begin(); it != goals_.end();) {
            if (it->second.result.empty()) it = erase_goal(it); else ++it;
        }
        for (auto &item : rpcs_)
            if (item->remote) item->expose(item->is_action() && has_goal(*item));
    }
    bool has_goal(Rpc &item)
    {
        auto it = goals_.lower_bound({item.endpoint, {}});
        for (; it != goals_.end() && it->first.first == item.endpoint; ++it)
            if (it->second.remote) return true;
        return false;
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
            return identified_;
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
            if (online) maintain_radio_rate();
            // Keep ROS graph/RPC maintenance at its original 10 ms cadence.
            if (milliseconds() < next_maintenance_) return;
            next_maintenance_ = milliseconds() + 10;
            if (online && milliseconds() >= next_graph_) {
                configure();
                next_graph_ = milliseconds() + 250;
            }
            expire_remote_calls();
            expire_goals();
            if (online) { expire_views(); }
            for (auto &item : rpcs_)
                if (item->remote)
                    update_availability(*item);
        } catch (const std::exception &error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000, "%s", error.what());
        }
    }
    rclcpp::Clock diagnostics_clock_{RCL_STEADY_TIME};
    Link link_;
    std::unique_ptr<TransportServices> transport_services_;
    BootTool boot_tool_;
    std::string esptool_path_, last_error_;
    uint64_t disconnect_count_ = 0;
    Bytes last_mac_;
    uint16_t profile_version_ = 0, radio_payload_limit_ = 0, peer_limit_ = 0;
    bool paused_ = false, bootloader_ = false, synchronized_ = false;
    bool routed_supported_ = false;
    int64_t rate_requested_ = 1000;
    uint32_t rate_applied_ = 0;
    bool rate_pending_ = false;
    uint64_t rate_retry_ = 0, rate_deadline_ = 0;
    std::string rate_error_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr rate_validator_;
    bool target_bootloader_ = false;
    uint64_t mode_deadline_ = 0, mode_timeout_ = 10000;
    std::shared_ptr<rmw_request_id_t> mode_request_;
    rclcpp::Service<SetBootloader>::SharedPtr mode_service_;
    rclcpp::Service<ConnectionState>::SharedPtr state_service_;
    uint16_t scope_;
    uint8_t channel_;
    uint32_t session_, sequence_ = 0;
    uint64_t retention_, recovery_;
    Goals goals_;
    std::vector<std::shared_ptr<Action>> remote_actions_;
    double timeout_, discovery_timeout_;
    uint64_t tx_topic_messages_ = 0;
    uint64_t next_maintenance_ = 0;
    uint64_t next_graph_ = 0;
    uint64_t next_reconnect_ = 0;
    bool offline_ = false, identified_ = false;

    std::vector<TopicPublisher> publishers_;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
    std::vector<std::unique_ptr<Rpc>> rpcs_;
    std::map<Bytes, RemoteView> views_;
    std::map<Bytes, Pending> pending_;
    std::map<std::pair<Rpc *, int64_t>, RemoteCall> remote_calls_;
    Bytes configuration_;
    std::shared_ptr<SerialEvents> serial_events_;
    std::shared_ptr<RpcEvents> rpc_events_;
    std::shared_ptr<rclcpp::ParameterEventHandler> parameter_events_;
    rclcpp::ParameterCallbackHandle::SharedPtr maintenance_parameter_;
    rclcpp::ParameterCallbackHandle::SharedPtr rate_parameter_;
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
