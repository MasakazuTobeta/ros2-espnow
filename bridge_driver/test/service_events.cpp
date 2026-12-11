#include "../src/service_events.hpp"
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <functional>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;

void require(bool value)
{
    if (!value) throw std::runtime_error("Service readiness check failed");
}

void until(const std::function<bool()> &predicate)
{
    auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!predicate()) {
        if (std::chrono::steady_clock::now() >= deadline)
            throw std::runtime_error("Service readiness test timed out");
        std::this_thread::sleep_for(1ms);
    }
}

class WaitSet {
public:
    explicit WaitSet(rcl_context_t *context)
    {
        host::check(rcl_wait_set_init(&set_, 0, 1, 0, 1, 1, 0, context,
                                      rcl_get_default_allocator()), "test wait set init");
    }
    ~WaitSet()
    {
        auto result = rcl_wait_set_fini(&set_);
        (void)result;
    }
    std::shared_ptr<void> wait(host::ServiceEvents &events)
    {
        host::check(rcl_wait_set_clear(&set_), "test wait set clear");
#if RCLCPP_VERSION_MAJOR >= 28
        events.add_to_wait_set(set_);
#else
        events.add_to_wait_set(&set_);
#endif
        auto result = rcl_wait(&set_, 100000000);
        require(result == RCL_RET_OK || result == RCL_RET_TIMEOUT);
#if RCLCPP_VERSION_MAJOR >= 28
        bool ready = events.is_ready(set_);
#else
        bool ready = events.is_ready(&set_);
#endif
        return ready ? events.take_data() : nullptr;
    }
private:
    rcl_wait_set_t set_ = rcl_get_zero_initialized_wait_set();
};

void native_requests_and_responses(rclcpp::Node &node)
{
    auto handle = node.get_node_base_interface()->get_rcl_node_handle();
    host::ServiceEvents::Endpoints endpoints;
    endpoints.push_back(std::make_unique<host::Rpc>(handle, "/ready_proxy", "std_srvs/srv/Trigger", true));
    endpoints.push_back(std::make_unique<host::Rpc>(handle, "/ready_backend", "std_srvs/srv/Trigger", false));
    unsigned requests = 0, responses = 0;
    host::ServiceEvents events(endpoints, [&](host::Rpc &rpc) {
        rmw_request_id_t header;
        if (rpc.remote) {
            require(rpc.take_request(header));
            ++requests;
            rpc.answer(header);
        } else {
            require(rpc.take_response(header));
            ++responses;
        }
    });
    endpoints[0]->topology_changed = [&]() { events.changed(); };
    endpoints[0]->expose(true);
    host::Rpc caller(handle, "/ready_proxy", "std_srvs/srv/Trigger", false);
    host::Rpc backend(handle, "/ready_backend", "std_srvs/srv/Trigger", true);
    backend.expose(true);
    until([&]() { return caller.available() && endpoints[1]->available(); });
    WaitSet wait(node.get_node_base_interface()->get_context()->get_rcl_context().get());
    for (unsigned i = 0; i < 10; ++i) caller.call();
    until([&]() {
        auto data = wait.wait(events);
        if (data) events.execute(data);
        return requests == 10;
    });
    endpoints[1]->call();
    rmw_request_id_t header;
    until([&]() { return backend.take_request(header); });
    backend.answer(header);
    until([&]() {
        auto data = wait.wait(events);
        if (data) events.execute(data);
        return responses == 1;
    });
    caller.call();
    std::shared_ptr<void> stale;
    until([&]() { stale = wait.wait(events); return bool(stale); });
    endpoints[0]->expose(false);
    endpoints[0]->expose(true);
    events.execute(stale);
    require(requests == 10);
    require(events.get_number_of_ready_clients() == 1);
    require(events.get_number_of_ready_services() == 1);
    endpoints[0]->expose(false);
    require(events.get_number_of_ready_services() == 1);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    {
        auto node = std::make_shared<rclcpp::Node>("service_readiness_test");
        native_requests_and_responses(*node);
    }
    rclcpp::shutdown();
}
