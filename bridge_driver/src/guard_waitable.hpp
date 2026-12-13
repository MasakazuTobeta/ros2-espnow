#pragma once
#include <functional>
#include <utility>
#include <rclcpp/guard_condition.hpp>
#include <rclcpp/timer.hpp>
#include <rclcpp/version.h>
#include <rclcpp/waitable.hpp>
#include <memory>
#include <vector>

namespace host {
// Keep the ROS distribution-specific Waitable signatures in one place.
class GuardWaitable : public rclcpp::Waitable {
public:
    size_t get_number_of_ready_guard_conditions() override { return 1; }
#if RCLCPP_VERSION_MAJOR >= 28
    void add_to_wait_set(rcl_wait_set_t &set) override { add(set); }
    bool is_ready(const rcl_wait_set_t &set) override { return ready(set); }
    void execute(const std::shared_ptr<void> &data) override { process(data); }
#else
    void add_to_wait_set(rcl_wait_set_t *set) override { add(*set); }
    bool is_ready(rcl_wait_set_t *set) override { return ready(*set); }
    void execute(std::shared_ptr<void> &data) override { process(data); }
#endif
    std::shared_ptr<void> take_data_by_entity_id(size_t) override { return take_data(); }
    void set_on_ready_callback(std::function<void(size_t, int)> callback) override
    {
        guard_.set_on_trigger_callback(
            [callback = std::move(callback)](size_t count) { callback(count, 0); });
    }
    void clear_on_ready_callback() override { guard_.set_on_trigger_callback(nullptr); }
#if RCLCPP_VERSION_MAJOR > 28
    std::vector<rclcpp::TimerBase::SharedPtr> get_timers() const override { return {}; }
#endif
protected:
    rclcpp::GuardCondition guard_;
private:
    virtual void add(rcl_wait_set_t &set) = 0;
    virtual bool ready(const rcl_wait_set_t &set) = 0;
    virtual void process(const std::shared_ptr<void> &data) = 0;
};
}
