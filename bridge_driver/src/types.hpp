#pragma once
#include "../../esp_now/common/spinel.hpp"
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>
#include <rmw/rmw.h>
#include <dlfcn.h>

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
    explicit TypeLibrary(const std::string &type)
    {
        auto first = type.find('/');
        auto last = type.rfind('/');
        if (first == last) throw std::runtime_error("Expected package/kind/Type");
        package_ = type.substr(0, first);
        suffix_ = package_ + "__" + type.substr(first + 1, last - first - 1) + "__" +
                  type.substr(last + 1);
        auto directory = ament_index_cpp::get_package_prefix(package_) + "/lib/lib" + package_;
        cpp_ = dlopen((directory + "__rosidl_typesupport_cpp.so").c_str(), RTLD_NOW);
        introspection_ = dlopen((directory + "__rosidl_typesupport_introspection_cpp.so").c_str(),
                               RTLD_NOW);
        if (!cpp_ || !introspection_) throw std::runtime_error("Type support unavailable: " + type);
    }
    ~TypeLibrary()
    {
        if (cpp_) dlclose(cpp_);
        if (introspection_) dlclose(introspection_);
        if (service_library_) dlclose(service_library_);
    }
    const rosidl_service_type_support_t *service_support()
    {
        using Handle = const rosidl_service_type_support_t *(*)();
        auto suffix = "__get_service_type_support_handle__" + suffix_;
        auto handle = reinterpret_cast<Handle>(dlsym(cpp_, ("rosidl_typesupport_cpp" + suffix).c_str()));
        if (handle) return handle();
        // Iron omits the C entry point from its generic C++ service dispatch library.
        if (std::string(rmw_get_implementation_identifier()) != "rmw_fastrtps_cpp")
            return load<rosidl_service_type_support_t>("service", "", true);
        auto name = "lib" + package_ + "__rosidl_typesupport_fastrtps_cpp.so";
        service_library_ = dlopen(name.c_str(), RTLD_NOW);
        if (service_library_)
            handle = reinterpret_cast<Handle>(dlsym(service_library_, ("rosidl_typesupport_fastrtps_cpp" + suffix).c_str()));
        if (!handle) throw std::runtime_error("Missing Fast DDS service support for " + suffix_);
        return handle();
    }
    template<class T>
    const T *load(const std::string &kind, const std::string &extension = "", bool intro = false)
    {
        std::string prefix = intro ? "rosidl_typesupport_introspection_cpp" : "rosidl_typesupport_cpp";
        auto symbol = prefix + "__get_" + kind + "_type_support_handle__" + suffix_ + extension;
        auto function = reinterpret_cast<const T *(*)()>(
            dlsym(intro ? introspection_ : cpp_, symbol.c_str()));
        if (!function) throw std::runtime_error("Missing type support symbol: " + symbol);
        return function();
    }
private:
    std::string package_, suffix_;
    void *cpp_ = nullptr, *introspection_ = nullptr, *service_library_ = nullptr;
};
class Message {
public:
    Message(TypeLibrary &library, const std::string &suffix)
        : support(library.load<rosidl_message_type_support_t>("message", suffix)),
          members_(static_cast<const rosidl_typesupport_introspection_cpp::MessageMembers *>(
              library.load<rosidl_message_type_support_t>("message", suffix, true)->data))
    {
        data = ::operator new(members_->size_of_);
        members_->init_function(data, rosidl_runtime_cpp::MessageInitialization::ALL);
    }
    ~Message()
    {
        members_->fini_function(data);
        ::operator delete(data);
    }
    bridge::Bytes serialize()
    {
        rclcpp::SerializedMessage serialized;
        check(rmw_serialize(data, support, &serialized.get_rcl_serialized_message()), "serialize");
        const auto &raw = serialized.get_rcl_serialized_message();
        return bridge::Bytes(raw.buffer, raw.buffer + raw.buffer_length);
    }
    void deserialize(const bridge::Bytes &bytes)
    {
        rclcpp::SerializedMessage serialized(bytes.size());
        auto &raw = serialized.get_rcl_serialized_message();
        std::copy(bytes.begin(), bytes.end(), raw.buffer);
        raw.buffer_length = bytes.size();
        deserialize(serialized);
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
            if (std::string(member.name_) == "goal_id" ||
                std::string(member.name_) == "goal_info") {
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
