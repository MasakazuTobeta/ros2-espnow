#pragma once
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/typesupport_helpers.hpp>

namespace host {
// Humble's generic callback omits MessageInfo. Filter at the dispatch boundary.
class FilteredSubscription : public rclcpp::GenericSubscription {
public:
    using rclcpp::GenericSubscription::GenericSubscription;
    std::function<bool(const rclcpp::MessageInfo &)> reject;
    void handle_serialized_message(
        const std::shared_ptr<rclcpp::SerializedMessage> &message,
        const rclcpp::MessageInfo &info) override
    {
        if (!reject || !reject(info))
            rclcpp::GenericSubscription::handle_serialized_message(message, info);
    }
};
}
