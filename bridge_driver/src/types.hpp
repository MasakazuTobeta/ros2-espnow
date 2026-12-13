#pragma once
#include "../../esp_now/common/spinel.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/typesupport_helpers.hpp>
#include <rclcpp/version.h>
#include <rcpputils/shared_library.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>
#include <rmw/rmw.h>

namespace host {
inline void check(rcl_ret_t result, const char *operation)
{
    if (result != RCL_RET_OK) {
        std::string message = std::string(operation) + ": " + rcl_get_error_string().str;
        rcl_reset_error();
        throw std::runtime_error(message);
    }
}
class TypeLibrary {
public:
    explicit TypeLibrary(const std::string &type) : type_(type) {}
    const rosidl_message_type_support_t *message(const std::string &suffix, bool introspect = false)
    {
#if RCLCPP_VERSION_MAJOR >= 28
        auto get = rclcpp::get_message_typesupport_handle;
#else
        auto get = rclcpp::get_typesupport_handle;
#endif
        return get(type_ + suffix, introspect ? intro : cpp, introspect ? *members_ : *messages_);
    }
    const rosidl_service_type_support_t *service_support()
    {
#if RCLCPP_VERSION_MAJOR >= 28
        return rclcpp::get_service_typesupport_handle(type_, cpp, *messages_);
#else
        // Humble and Iron lack the service helper. Iron also omits the generic service symbol.
        std::string suffix = "__get_service_type_support_handle__";
        for (char ch : type_) {
            if (ch == '/') suffix += "__";
            else suffix += ch;
        }
        auto symbol = cpp + suffix;
        auto library = messages_;
        if (!library->has_symbol(symbol)) {
            if (std::string(rmw_get_implementation_identifier()) == "rmw_fastrtps_cpp") {
                const std::string fast = "rosidl_typesupport_fastrtps_cpp";
                library = fast_ = rclcpp::get_typesupport_library(type_, fast);
                symbol = fast + suffix;
            } else {
                library = members_;
                symbol = intro + suffix;
            }
        }
        using Handle = const rosidl_service_type_support_t *(*)();
        return reinterpret_cast<Handle>(library->get_symbol(symbol))();
#endif
    }
private:
    static constexpr auto cpp = "rosidl_typesupport_cpp";
    static constexpr auto intro = "rosidl_typesupport_introspection_cpp";
    std::string type_;
    std::shared_ptr<rcpputils::SharedLibrary> messages_ = rclcpp::get_typesupport_library(type_, cpp);
    std::shared_ptr<rcpputils::SharedLibrary> members_ = rclcpp::get_typesupport_library(type_, intro);
    std::shared_ptr<rcpputils::SharedLibrary> fast_;
};
inline bridge::ByteView serialized_view(const rclcpp::SerializedMessage &message)
{
    const auto &raw = message.get_rcl_serialized_message();
    return {raw.buffer, raw.buffer_length};
}

inline rclcpp::SerializedMessage serialized_message(bridge::ByteView bytes)
{
    rclcpp::SerializedMessage message(bytes.size());
    auto &raw = message.get_rcl_serialized_message();
    std::copy(bytes.begin(), bytes.end(), raw.buffer);
    raw.buffer_length = bytes.size();
    return message;
}

class Message {
public:
    Message(TypeLibrary &library, const std::string &suffix)
        : support(library.message(suffix)),
          members_(static_cast<const rosidl_typesupport_introspection_cpp::MessageMembers *>(
              library.message(suffix, true)->data))
    {
        data = ::operator new(members_->size_of_);
        members_->init_function(data, rosidl_runtime_cpp::MessageInitialization::ALL);
    }
    ~Message()
    {
        members_->fini_function(data);
        ::operator delete(data);
    }
    rclcpp::SerializedMessage serialize()
    {
        rclcpp::SerializedMessage serialized;
        check(rmw_serialize(data, support, &serialized.get_rcl_serialized_message()), "serialize");
        return serialized;
    }
    void deserialize(const rclcpp::SerializedMessage &serialized)
    {
        check(rmw_deserialize(&serialized.get_rcl_serialized_message(), support, data), "deserialize");
    }
    void reset()
    {
        members_->fini_function(data);
        members_->init_function(data, rosidl_runtime_cpp::MessageInitialization::ALL);
    }
    Message(const Message &) = delete;
    Message &operator=(const Message &) = delete;
    bridge::Bytes uuid() const
    {
        for (uint32_t i = 0; i < members_->member_count_; ++i) {
            const auto &member = members_->members_[i];
            const std::string_view name(member.name_);
            if (name == "goal_id" || name == "goal_info") {
                auto start = static_cast<const uint8_t *>(data) + member.offset_;
                return bridge::Bytes(start, start + 16);
            }
        }
        throw std::runtime_error("Message has no goal identifier");
    }
    void *data;
    const rosidl_message_type_support_t *support;
private:
    const rosidl_typesupport_introspection_cpp::MessageMembers *members_;
};
}
