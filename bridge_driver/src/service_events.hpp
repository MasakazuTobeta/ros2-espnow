#pragma once
#include "rpc.hpp"
#include <rclcpp/guard_condition.hpp>
#include <rclcpp/timer.hpp>
#include <rclcpp/version.h>
#include <rclcpp/waitable.hpp>
#include <memory>
#include <vector>

namespace host {
// Native RCL Service endpoints participate in the driver's single executor.
// Configured objects and roles stay fixed while the executor is attached.
class ServiceEvents : public rclcpp::Waitable {
public:
    using Endpoints = std::vector<std::unique_ptr<Rpc>>;
    ServiceEvents(const Endpoints &endpoints, std::function<void(Rpc &)> process)
        : endpoints_(endpoints), process_(std::move(process)) {}
    void changed()
    {
        ++generation_;
        guard_.trigger();
    }
    size_t get_number_of_ready_clients() override { return count(true); }
    size_t get_number_of_ready_services() override { return count(false); }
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
    std::shared_ptr<void> take_data() override { return ready_; }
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
private:
    struct Watched { Rpc *rpc; bool client; size_t index; };
    struct Ready { uint64_t generation; std::vector<Rpc *> endpoints; };
    // Reserve capacity for every configured role, including hidden proxies.
    // Newer executors cache Waitable sizes until their entity collection changes.
    size_t count(bool clients) const
    {
        size_t result = 0;
        for (const auto &rpc : endpoints_)
            if (rpc->kind == "services")
                result += clients ? !rpc->remote : rpc->remote;
        return result;
    }
    void add(rcl_wait_set_t &set)
    {
        watched_.clear();
        snapshot_ = generation_;
        check(rcl_wait_set_add_guard_condition(&set, &guard_.get_rcl_guard_condition(), nullptr),
              "Service topology guard");
        for (const auto &rpc : endpoints_)
            if (rpc->kind == "services") add_endpoint(set, *rpc);
    }
    void add_endpoint(rcl_wait_set_t &set, Rpc &rpc)
    {
        size_t index;
        if (auto client = rpc.client_handle()) {
            check(rcl_wait_set_add_client(&set, client, &index), "Service client wait set");
            watched_.push_back({&rpc, true, index});
        } else if (auto service = rpc.server_handle()) {
            check(rcl_wait_set_add_service(&set, service, &index), "Service server wait set");
            watched_.push_back({&rpc, false, index});
        }
    }
    bool ready(const rcl_wait_set_t &set)
    {
        ready_ = std::make_shared<Ready>(Ready{snapshot_, {}});
        // A prior ROS/USB callback may have withdrawn or recreated a service.
        if (snapshot_ != generation_) return false;
        for (const auto &entry : watched_) {
            bool available = entry.client ? set.clients[entry.index] != nullptr
                                          : set.services[entry.index] != nullptr;
            if (available) ready_->endpoints.push_back(entry.rpc);
        }
        return !ready_->endpoints.empty();
    }
    void process(const std::shared_ptr<void> &data)
    {
        auto ready = std::static_pointer_cast<Ready>(data);
        if (!ready) return;
        for (auto rpc : ready->endpoints) {
            if (ready->generation != generation_) break;
            process_(*rpc);
        }
    }
    const Endpoints &endpoints_;
    std::function<void(Rpc &)> process_;
    rclcpp::GuardCondition guard_;
    uint64_t generation_ = 0, snapshot_ = 0;
    std::vector<Watched> watched_;
    std::shared_ptr<Ready> ready_;
};
}
