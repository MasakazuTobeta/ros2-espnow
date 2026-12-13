#pragma once
#include "rpc.hpp"
#include "guard_waitable.hpp"
#include <memory>
#include <vector>

namespace host {
// Native RCL Service and Action RPC endpoints participate in the driver's single executor.
// Configured objects and roles stay fixed while the executor is attached.
class RpcEvents : public GuardWaitable {
public:
    using Endpoints = std::vector<std::unique_ptr<Rpc>>;
    RpcEvents(const Endpoints &endpoints, std::function<void(Rpc &)> process)
        : endpoints_(endpoints), process_(std::move(process))
    {
        // Reserve slots even for hidden proxies. Executors may cache wait set sizes.
        for (const auto &rpc : endpoints_) servers_ += rpc->remote;
    }
    void changed()
    {
        ++generation_;
        guard_.trigger();
    }
    size_t get_number_of_ready_clients() override { return endpoints_.size() - servers_; }
    size_t get_number_of_ready_services() override { return servers_; }
    std::shared_ptr<void> take_data() override { return ready_; }
private:
    struct Watched { Rpc *rpc; bool client; size_t index; };
    struct Ready { uint64_t generation; std::vector<Rpc *> endpoints; };
    size_t servers_ = 0;
    void add(rcl_wait_set_t &set) override
    {
        watched_.clear();
        snapshot_ = generation_;
        check(rcl_wait_set_add_guard_condition(&set, &guard_.get_rcl_guard_condition(), nullptr),
              "RPC topology guard");
        for (const auto &rpc : endpoints_)
            add_endpoint(set, *rpc);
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
    bool ready(const rcl_wait_set_t &set) override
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
    void process(const std::shared_ptr<void> &data) override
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
    uint64_t generation_ = 0, snapshot_ = 0;
    std::vector<Watched> watched_;
    std::shared_ptr<Ready> ready_;
};
}
