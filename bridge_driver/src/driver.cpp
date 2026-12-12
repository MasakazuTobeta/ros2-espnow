#include "link.hpp"
#include "serial_events.hpp"
#include "rpc_events.hpp"
#include "boot_tool.hpp"
#include "transport_peers.hpp"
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
// Read-only NCP observations for ROS availability and exchange correlation.
struct RemoteView {
    uint64_t expires = 0;
    uint32_t handle = 0;
    std::map<std::string, uint64_t> routes;
};
struct Goal {
    Bytes uuid, mac;
    uint32_t name_hash, type_hash;
    bool remote;
    uint64_t expires = 0;
    Bytes result;
    std::optional<int8_t> sent_status{};
    std::optional<action_msgs::msg::GoalStatus> pending_status{};
    bool accepted = false;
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
        transport_peers_ = std::make_unique<TransportPeers>(*this, link_, [this]() {
            return !offline_ && !paused_ && link_.is_open() && !link_.mac.empty();
        });
        setup_radio_rate();
        link_.ready = [this]() { synchronize_link(); };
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
    void synchronize_link()
    {
        last_mac_ = link_.mac;
        profile_version_ = link_.profile_version;
        radio_payload_limit_ = link_.radio_payload_limit;
        peer_limit_ = link_.peer_limit;
        synchronized_ = false;
        routed_supported_ = false;
        views_.clear();
        purge_routes();
        link_.command(2, bridge::routed_property, {}, [this](unsigned status) {
            if (status) routed_supported_ = false;
        });
        Bytes discovery;
        bridge::number(discovery, uint32_t(discovery_timeout_), 4);
        discovery.push_back(1);
        link_.command(3, bridge::discovery_property, discovery, [this](unsigned status) {
            if (status) RCLCPP_ERROR(get_logger(), "ESP discovery configuration rejected; upgrade firmware");
        });
        configuration_.clear();
        reset_radio_rate();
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
    void reset_radio_rate()
    {
        rate_requested_ = get_parameter("phy_rate_kbps").as_int();
        rate_applied_ = 0;
        rate_pending_ = false;
        rate_error_.clear();
        rate_retry_ = 0;
        rate_deadline_ = milliseconds() + 5000;
        maintain_radio_rate();
    }
    void request_radio_rate()
    {
        auto requested = get_parameter("phy_rate_kbps").as_int();
        if (requested == rate_requested_) return;
        rate_requested_ = requested;
        rate_error_.clear();
        rate_retry_ = 0;
        rate_deadline_ = milliseconds() + 5000;
        maintain_radio_rate();
    }
    void maintain_radio_rate()
    {
        if (rate_pending_ || rate_applied_ == rate_requested_ || !rate_error_.empty()) return;
        if (paused_ || offline_ || link_.mac.empty() || milliseconds() < rate_retry_) return;
        if (milliseconds() >= rate_deadline_) { rate_error_ = "Radio rate application timed out"; return; }
        Bytes value;
        bridge::number(value, rate_requested_, 4);
        const auto requested = rate_requested_;
        link_.command(3, bridge::rate_property, value,
            [this, requested](unsigned status) { radio_rate_completed(requested, status); }, {}, rate_deadline_);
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
    void purge_routes()
    {
        link_.command(3, bridge::routes_property, {}, [this](unsigned status) {
            if (status) RCLCPP_ERROR(get_logger(), "NCP route purge rejected; upgrade firmware");
        });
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
            if (rpc.remote) handle_local_request(rpc);
            else handle_local_response(rpc);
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
             << ",\"routed_sends_supported\":" << routed_supported_
             << ",\"requested_phy_rate_kbps\":" << get_parameter("phy_rate_kbps").as_int()
             << ",\"applied_phy_rate_kbps\":" << (rate_applied_ ? std::to_string(rate_applied_) : "null")
             << ",\"phy_rate_pending\":" << rate_pending_
             << ",\"phy_rate_error\":" << json_string(rate_error_)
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
    static uint32_t lifespan_ms(const rclcpp::QoS &quality)
    {
        const auto &duration = quality.get_rmw_qos_profile().lifespan;
        return duration.sec * 1000 + duration.nsec / 1000000;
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
        const auto quality = config::qos(entry, "qos", true);
        const auto lifespan = lifespan_ms(quality);
        if (item->rx) item->publisher = create_generic_publisher(item->name, item->type, quality);
        if (item->tx) {
            item->subscription = filtered_subscription(item->name, item->type, quality,
                [this, weak = std::weak_ptr<Topic>(item), lifespan](
                    const rclcpp::SerializedMessage &message, const rclcpp::MessageInfo &info) {
                    auto item = weak.lock();
                    if (!item) return;
                    ++tx_topic_messages_;
                    send_sample(bridge::acknowledged_topic_code, item->name_hash, item->type_hash,
                                message, lifespan, info);
                });
        }
        topics_.push_back(item);
    }
    void rpc(const std::string &name, const std::string &type, bool remote,
             uint32_t name_hash, uint32_t type_hash, uint16_t operation,
             const rmw_qos_profile_t &quality = rmw_qos_profile_services_default)
    {
        auto item = std::make_unique<Rpc>(get_node_base_interface()->get_rcl_node_handle(),
                                          name, type, remote, quality);
        item->name_hash = name_hash;
        item->type_hash = type_hash;
        item->operation = operation;
        rpcs_.push_back(std::move(item));
    }
    void add_service(const YAML::Node &entry)
    {
        auto name = entry["name"].as<std::string>();
        auto type = entry["type"].as<std::string>();
        rpc(name, type, entry["role"].as<std::string>() == "client",
            hash(name), hash(type), bridge::service_request, config::qos(entry).get_rmw_qos_profile());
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
            action->name_hash, action->type_hash, bridge::send_goal_request, quality);
        rpc(name + "/_action/cancel_goal", "action_msgs/srv/CancelGoal", remote,
            action->name_hash, action->type_hash, bridge::cancel_goal_request, quality);
        rpc(name + "/_action/get_result", type + "_GetResult", remote,
            action->name_hash, action->type_hash, bridge::get_result_request, quality);
        action->remote = remote;
        action->library = std::make_shared<TypeLibrary>(type);
        action->feedback = std::make_shared<Message>(*action->library, "_FeedbackMessage");
        setup_updates(action, config::qos(entry, "feedback_qos", true));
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
            action->subscription = filtered_subscription(
                feedback_name, action->type + "_FeedbackMessage", feedback_qos,
                [this, weak = std::weak_ptr<Action>(action), lifespan = lifespan_ms(feedback_qos)](
                    const rclcpp::SerializedMessage &message, const rclcpp::MessageInfo &info) {
                    auto action = weak.lock();
                    if (!action) return;
                    action->feedback->deserialize(message);
                    if (auto goal = server_goal(*action, action->feedback->uuid()))
                        send_sample(bridge::acknowledged_feedback_code, action->name_hash,
                                    action->type_hash, message, lifespan, info, goal->mac);
                });
            action->status_subscription = create_subscription<action_msgs::msg::GoalStatusArray>(
                status_name, rclcpp::QoS(1).transient_local(),
                [this, weak = std::weak_ptr<Action>(action)](action_msgs::msg::GoalStatusArray::SharedPtr status) {
                    auto action = weak.lock();
                    if (!action) return;
                    for (const auto &goal : status->status_list) send_status(*action, goal);
                });
        }
    }
    std::string goal_key(uint32_t name, uint32_t type, const Bytes &uuid)
    {
        return route_key("actions", name, type) + "/" + std::string(uuid.begin(), uuid.end());
    }
    Goal *server_goal(const Action &action, const Bytes &uuid)
    {
        auto found = goals_.find(goal_key(action.name_hash, action.type_hash, uuid));
        return found != goals_.end() && !found->second.remote ? &found->second : nullptr;
    }
    void send_status(Action &action, const action_msgs::msg::GoalStatus &status)
    {
        const auto &id = status.goal_info.goal_id.uuid;
        auto goal = server_goal(action, Bytes(id.begin(), id.end()));
        if (!goal) return;
        if (!goal->accepted) goal->pending_status = status;
        else forward_status(*goal, status);
    }
    void forward_status(Goal &goal, const action_msgs::msg::GoalStatus &status)
    {
        if (goal.sent_status == status.status) return;
        rclcpp::SerializedMessage serialized;
        rclcpp::Serialization<action_msgs::msg::GoalStatus> codec;
        codec.serialize_message(&status, &serialized);
        if (send_stream(bridge::status_code, goal.name_hash, goal.type_hash, serialized, goal.mac))
            goal.sent_status = status.status;
    }
    void publish_action_update(const bridge::RadioFrame &frame, uint32_t name, uint32_t type,
                               const rclcpp::SerializedMessage &message)
    {
        for (auto &action : actions_) {
            if (!action->remote || action->name_hash != name || action->type_hash != type) continue;
            if (frame.function == bridge::status_code) status_received(*action, frame.source, message);
            else feedback_received(*action, frame.source, message);
        }
    }
    bool owns_goal(Action &action, const Bytes &mac, const Bytes &uuid)
    {
        auto goal = goals_.find(goal_key(action.name_hash, action.type_hash, uuid));
        return goal != goals_.end() && goal->second.mac == mac;
    }
    void feedback_received(Action &action, const Bytes &mac, const rclcpp::SerializedMessage &message)
    {
        action.feedback->deserialize(message);
        if (!owns_goal(action, mac, action.feedback->uuid())) return;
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
        action_msgs::msg::GoalStatusArray array;
        for (const auto &item : action.statuses) array.status_list.push_back(item.second);
        action.status_publisher->publish(array);
    }
    std::string route_key(const std::string &kind, uint32_t name, uint32_t type)
    {
        return kind + "/" + hexadecimal(name) + "/" + hexadecimal(type);
    }
    std::set<Bytes> observed_servers(const std::string &kind, uint32_t name, uint32_t type)
    {
        std::set<Bytes> result;
        auto key = route_key(kind, name, type);
        for (const auto &[mac, peer] : views_) {
            auto route = peer.routes.find(key);
            if (peer.handle && route != peer.routes.end() && route->second > milliseconds())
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
    Bytes advertisement_configuration()
    {
        Bytes config{1, channel_};
        bridge::number(config, scope_, 2);
        for (const auto &topic : topics_)
            if (topic->rx) descriptor(config, 0, topic->name_hash, topic->type_hash);
        for (const auto &item : rpcs_)
            if (!item->remote && bridge::initial_request(item->operation) && item->available())
                descriptor(config, item->is_action() ? 2 : 1,
                           item->name_hash, item->type_hash);
        return config;
    }
    void configure()
    {
        if (rate_applied_ != rate_requested_) return;
        auto config = advertisement_configuration();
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
    bool send_payload(const Bytes &mac, uint16_t operation, bridge::ByteView prefix,
                      bridge::ByteView body, const Bytes &request_id = {}, uint64_t deadline = 0,
                      uint8_t retry_ms = 0)
    {
        if (paused_ || link_.mac.empty() || rate_applied_ != get_parameter("phy_rate_kbps").as_int())
            return false;
        const auto size = bridge::radio_envelope_size + prefix.size() + body.size();
        if (size > bridge::radio_frame_limit) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                "Oversized frame (%zu bytes, limit %zu)", size, bridge::radio_frame_limit);
            return false;
        }
        if (bridge::topic_data_code(operation) || (mac.empty() && bridge::initial_request(operation)))
            return enqueue_routed(0, operation, size, prefix, body, request_id, deadline, retry_ms);
        auto view = views_.find(mac);
        return view != views_.end() && view->second.handle &&
               enqueue_routed(view->second.handle, operation, size, prefix, body, request_id, deadline, retry_ms);
    }
    bool send_stream(uint16_t operation, uint32_t name, uint32_t type,
                     const rclcpp::SerializedMessage &message, const Bytes &peer = {},
                     uint64_t deadline = 0, uint8_t retry_ms = 0)
    {
        const auto &raw = message.get_rcl_serialized_message();
        auto prefix = bridge::acknowledged_sample(operation) ? next_id() : Bytes{};
        prefix.reserve(prefix.size() + 8);
        bridge::number(prefix, name, 4, true);
        bridge::number(prefix, type, 4, true);
        return send_payload(peer, operation, bridge::bytes_view(prefix),
                            {raw.buffer, raw.buffer_length}, {}, deadline, retry_ms);
    }
    void send_sample(uint16_t operation, uint32_t name, uint32_t type,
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
        send_stream(operation, name, type, message, peer, deadline, retry_ms);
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
        bridge::append_radio_frame(value, scope_, operation, link_.mac, prefix, body);
        link_.command(3, bridge::routed_property, std::move(value), [this](unsigned status) {
            if (status)
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                    "Radio submission failed (status %u)", status);
        }, request_id, deadline, retry_ms);
        return true;
    }
    void advertise_received(const bridge::RadioFrame &frame)
    {
        auto data = YAML::Load(std::string(frame.payload.begin(), frame.payload.end()));
        std::vector<std::string> keys;
        for (const std::string kind : {"services", "actions"}) {
            for (const auto &entry : data[kind])
                keys.push_back(kind + "/" + hexadecimal(std::stoul(entry["name_hash"].as<std::string>(), nullptr, 16)) + "/" +
                               hexadecimal(std::stoul(entry["type_hash"].as<std::string>(), nullptr, 16)));
        }
        auto &peer = views_.at(frame.source);
        peer.expires = milliseconds() + discovery_timeout_;
        for (const auto &key : keys) peer.routes[key] = peer.expires;
    }
    void expire_views()
    {
        std::set<Bytes> busy;
        for (const auto &entry : pending_) busy.insert(entry.second.mac);
        for (const auto &entry : remote_calls_) busy.insert(entry.second.mac);
        for (const auto &entry : goals_)
            if (entry.second.result.empty()) busy.insert(entry.second.mac);
        auto now = milliseconds();
        for (auto it = views_.begin(); it != views_.end();) {
            expire_observed_routes(it->second, now);
            if (it->second.handle && it->second.expires <= now && !busy.count(it->first)) {
                it = views_.erase(it);
            } else ++it;
        }
    }
    void expire_observed_routes(RemoteView &peer, uint64_t now)
    {
        for (auto it = peer.routes.begin(); it != peer.routes.end();) {
            if (it->second <= now) it = peer.routes.erase(it);
            else ++it;
        }
    }
    void property_received(uint32_t property, bridge::ByteView value)
    {
        try {
            if (property == bridge::routed_property && value.size() == 1) {
                routed_supported_ = value.front() == bridge::routed_encoding_version;
                if (!routed_supported_)
                    RCLCPP_ERROR(get_logger(), "Routed encoding %u is unsupported (expected %u)",
                        unsigned(value.front()), unsigned(bridge::routed_encoding_version));
            } else if (property == bridge::routed_property) {
                bridge::Reader reader(value);
                auto handle = reader.number(4);
                receive_routed(reader, handle);
            } else if (property == bridge::selected_property) selected(value);
            else if (property == bridge::expired_property) context_expired(value);
            else if (property == bridge::transport_peers_property) transport_peers_->received(value);
        } catch (const std::exception &error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                "Discarding invalid NCP notification: %s", error.what());
        }
    }
    void observe_peer(const Bytes &mac, uint32_t handle)
    {
        auto &view = views_[mac];
        view.handle = handle;
        view.expires = milliseconds() + discovery_timeout_;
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
        observe_peer(mac, handle);
        call.mac = mac;
        auto key = route_key(call.rpc->discovery_kind(), call.rpc->name_hash, call.rpc->type_hash);
        for (auto &entry : views_) entry.second.routes.erase(key);
        views_.at(mac).routes[key] = milliseconds() + discovery_timeout_;
        if (operation == bridge::send_goal_request)
            goals_.at(goal_key(call.rpc->name_hash, call.rpc->type_hash, call.goal)).mac = mac;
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
    bool context_known(const Bytes &mac) const
    {
        auto view = views_.find(mac);
        return view != views_.end() && view->second.handle;
    }
    void receive_routed(bridge::Reader &reader, uint32_t handle)
    {
        if (!synchronized_ || !routed_supported_ || !handle) return;
        auto source = reader.take(6);
        reader.take_view(7);
        auto frame = bridge::parse_radio(reader.take_view(reader.number(2)));
        if (link_.mac.empty() || frame.scope != scope_ || source != frame.source) return;
        observe_peer(source, handle);
        dispatch_frame(frame);
    }
    void dispatch_frame(const bridge::RadioFrame &frame)
    {
        switch (frame.function) {
        case bridge::advertisement_code:
            advertise_received(frame);
            return;
        case bridge::topic_code:
        case bridge::acknowledged_topic_code:
        case bridge::acknowledged_feedback_code:
        case bridge::feedback_code:
        case bridge::status_code:
            stream_received(frame);
            return;
        default:
            if (bridge::request_code(frame.function)) request_received(frame);
            else if (bridge::response_code(frame.function)) response_received(frame);
        }
    }
    void stream_received(const bridge::RadioFrame &frame)
    {
        bridge::Reader reader(frame.payload);
        if (bridge::acknowledged_sample(frame.function)) reader.take_view(8);
        auto name = reader.number(4, true);
        auto type = reader.number(4, true);
        auto body = reader.take_view(reader.remaining());
        rclcpp::SerializedMessage message(body.size());
        auto &raw = message.get_rcl_serialized_message();
        std::copy(body.begin(), body.end(), raw.buffer);
        raw.buffer_length = body.size();

        if (!bridge::topic_data_code(frame.function)) {
            publish_action_update(frame, name, type, message);
            return;
        }
        for (auto &topic : topics_)
            if (topic->rx && topic->name_hash == name && topic->type_hash == type)
                topic->publisher->publish(message);
    }
    void request_received(const bridge::RadioFrame &frame)
    {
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
    void accept_request(Rpc &item, const Bytes &mac, const Bytes &id)
    {
        Bytes uuid = item.is_action() ? item.request.uuid() : Bytes{};
        const bool is_send_goal = item.operation == bridge::send_goal_request;
        auto key = is_send_goal ? goal_key(item.name_hash, item.type_hash, uuid) : std::string{};
        if (is_send_goal && goals_.count(key)) {
            item.response.reset();
            send_response(mac, item, id, item.response.serialize());
            return;
        }
        auto sequence = item.call();
        if (is_send_goal)
            goals_[std::move(key)] = {uuid, mac, item.name_hash, item.type_hash, false, 0, {}};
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
        if (call.rpc->operation == bridge::get_result_request && !call.goal.empty())
            cache_result(*call.rpc, call.goal, body);
        if (call.rpc->operation == bridge::send_goal_request &&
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
    void handle_local_request(Rpc &item)
    {
        auto targets = observed_servers(item.discovery_kind(), item.name_hash, item.type_hash);
        availability(item, targets.size());
        rmw_request_id_t header;
        if (!item.take_request(header)) return;
        if (!admit(item, header, targets.size())) return;
        Bytes uuid;
        if (item.is_action()) uuid = item.request.uuid();
        Bytes mac;
        if (item.is_action() && !action_request(item, header, uuid, mac)) return;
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
        auto deadline = milliseconds() + uint64_t(timeout_);
        if (send_payload(mac, item.operation, bridge::bytes_view(payload), bridge::bytes_view(body),
                         id, deadline)) {
            pending_[id] = {&item, header, mac, deadline, uuid};
            if (item.operation == bridge::send_goal_request)
                goals_[goal_key(item.name_hash, item.type_hash, uuid)] =
                    {uuid, mac, item.name_hash, item.type_hash, true, 0, {}};
        }
    }
    bool admit(Rpc &item, rmw_request_id_t header, std::size_t targets)
    {
        if (!item.is_action() && targets != 1) return false;
        if (item.operation == bridge::send_goal_request && targets != 1) {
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
        if (item.operation == bridge::send_goal_request) {
            if (goals_.size() >= 1000 || goals_.count(key)) {
                *static_cast<bool *>(item.response.data) = false;
                item.answer(header);
                return false;
            }
            return true;
        }
        if (item.operation == bridge::cancel_goal_request && invalid_cancel(item, header)) return false;
        auto found = goals_.find(key);
        if (found == goals_.end()) {
            unknown_goal(item, header);
            return false;
        }
        if (item.operation == bridge::get_result_request && !found->second.result.empty()) {
            item.response.deserialize(found->second.result);
            item.answer(header);
            return false;
        }
        mac = found->second.mac;
        auto live = observed_servers("actions", item.name_hash, item.type_hash);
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
        if (item.operation == bridge::cancel_goal_request) {
            auto response = static_cast<action_msgs::srv::CancelGoal::Response *>(item.response.data);
            response->return_code = 2;
            response->goals_canceling.clear();
        } else {
            auto result = static_cast<int8_t *>(item.response.data);
            *result = 0;
        }
        item.answer(header);
    }
    void handle_local_response(Rpc &item)
    {
        rmw_request_id_t header;
        if (!item.take_response(header)) return;
        auto found = remote_calls_.find({&item, header.sequence_number});
        if (found == remote_calls_.end()) return;
        auto body = item.response.serialize();
        if (item.operation == bridge::get_result_request)
            cache_result(item, found->second.goal, body);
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
        auto found = goals_.find(goal_key(item.name_hash, item.type_hash, uuid));
        if (found == goals_.end()) return;
        auto &goal = found->second;
        goal.accepted = true;
        if (sent && goal.pending_status) forward_status(goal, *goal.pending_status);
        goal.pending_status.reset();
    }
    bool send_response(const Bytes &mac, const Rpc &item, const Bytes &id, const Bytes &body)
    {
        return send_payload(mac, item.operation + 1, bridge::bytes_view(id), bridge::bytes_view(body));
    }
    void expire_remote_calls()
    {
        for (auto it = remote_calls_.begin(); it != remote_calls_.end();) {
            if (it->second.deadline <= milliseconds()) {
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                    "Bridge call expired, remote outcome unknown");
                it = remote_calls_.erase(it);
            } else ++it;
        }
    }
    void expire_pending()
    {
        for (auto it = pending_.begin(); it != pending_.end();) {
            auto &call = it->second;
            if (call.deadline <= milliseconds() || (!call.mac.empty() && !context_known(call.mac))) {
                RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                    "Call to %s expired, outcome unknown", call.rpc->name.c_str());
                if (link_.cancel_unsent(it->first) && call.rpc->operation == bridge::send_goal_request)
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
        if (goal.remote) return observed_servers("actions", goal.name_hash, goal.type_hash).count(goal.mac);
        auto peer = views_.find(goal.mac);
        return peer != views_.end() && peer->second.expires > milliseconds();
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
        transport_peers_->disconnected();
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
                    availability(*item, observed_servers(item->discovery_kind(), item->name_hash, item->type_hash).size());
        } catch (const std::exception &error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), diagnostics_clock_, 5000, "%s", error.what());
        }
    }
    rclcpp::Clock diagnostics_clock_{RCL_STEADY_TIME};
    Link link_;
    std::unique_ptr<TransportPeers> transport_peers_;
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
