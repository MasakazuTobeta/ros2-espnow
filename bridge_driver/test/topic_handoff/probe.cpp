#include <chrono>
#include <cstdint>
#include <future>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>

#include "topic_handoff/msg/sample.hpp"

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Sample = topic_handoff::msg::Sample;
using Executor = rclcpp::executors::SingleThreadedExecutor;

constexpr auto timeout = 2s;
constexpr int warmup = 20;
constexpr int samples = 100;

struct Delivery {
    Clock::time_point received;
    bool same_allocation;
};

class Trial {
public:
    explicit Trial(bool check_ownership) : check_ownership_(check_ownership) {}

    std::future<Delivery> prepare(const Sample &message)
    {
        result_ = std::promise<Delivery>();
        expected_ = message.data;
        source_ = reinterpret_cast<std::uintptr_t>(&message);
        return result_.get_future();
    }

    void receive(const Sample &message, Clock::time_point received)
    {
        if (message.data != expected_) throw std::runtime_error("Received an unexpected payload");
        const bool same_allocation = check_ownership_ &&
            reinterpret_cast<std::uintptr_t>(&message) == source_;
        if (check_ownership_ && !same_allocation) {
            throw std::runtime_error("Intra-process delivery used a different allocation");
        }
        result_.set_value({received, same_allocation});
    }

private:
    bool check_ownership_;
    std::promise<Delivery> result_;
    Sample::_data_type expected_{};
    std::uintptr_t source_{0};
};

template<class Publisher>
void wait_for_subscription(const Publisher &publisher, Executor &executor)
{
    const auto deadline = Clock::now() + timeout;
    while (publisher.get_subscription_count() == 0) {
        if (Clock::now() >= deadline) throw std::runtime_error("Topic discovery timed out");
        executor.spin_some();
        std::this_thread::sleep_for(5ms);
    }
}

template<class Publish>
void measure(const std::string &mode, Executor &executor, Trial &trial, Publish publish)
{
    for (int index = 0; index < warmup + samples; ++index) {
        auto message = std::make_unique<Sample>();
        message->data.fill(static_cast<std::uint8_t>(index));
        auto delivery = trial.prepare(*message);
        const auto start = publish(std::move(message));
        if (executor.spin_until_future_complete(delivery, timeout) !=
            rclcpp::FutureReturnCode::SUCCESS) {
            throw std::runtime_error(mode + " delivery timed out");
        }
        const auto result = delivery.get();
        const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
            result.received - start);
        if (index >= warmup) {
            std::cout << mode << ',' << index - warmup << ',' << elapsed.count()
                      << ',' << result.same_allocation << '\n';
        }
        std::this_thread::sleep_until(start + 50ms);
    }
}

struct Nodes {
    explicit Nodes(const std::string &mode, bool intra = false)
        : publisher(mode + "_publisher", rclcpp::NodeOptions().use_intra_process_comms(intra)),
          subscriber(mode + "_subscriber", rclcpp::NodeOptions().use_intra_process_comms(intra))
    {
        executor.add_node(publisher.get_node_base_interface());
        executor.add_node(subscriber.get_node_base_interface());
    }

    rclcpp::Node publisher;
    rclcpp::Node subscriber;
    Executor executor;
};

void measure_generic()
{
    Trial trial(false);
    Nodes nodes("generic_dds");
    rclcpp::Serialization<Sample> serializer;
    const char *type = "topic_handoff/msg/Sample";
    auto pub = nodes.publisher.create_generic_publisher("generic_dds", type, 10);
    auto sub = nodes.subscriber.create_generic_subscription(
        "generic_dds", type, 10, [&](std::shared_ptr<rclcpp::SerializedMessage> serialized) {
            const auto received = Clock::now();
            Sample message;
            serializer.deserialize_message(serialized.get(), &message);
            trial.receive(message, received);
        });
    wait_for_subscription(*pub, nodes.executor);
    measure("generic_dds", nodes.executor, trial, [&](std::unique_ptr<Sample> message) {
        rclcpp::SerializedMessage serialized;
        serializer.serialize_message(message.get(), &serialized);
        const auto start = Clock::now();
        pub->publish(serialized);
        return start;
    });
}

void measure_typed(bool intra)
{
    const std::string mode = intra ? "typed_intra_process" : "typed_dds";
    Trial trial(intra);
    Nodes nodes(mode, intra);
    auto pub = nodes.publisher.create_publisher<Sample>(mode, 10);
    auto sub = nodes.subscriber.create_subscription<Sample>(
        mode, 10, [&](std::unique_ptr<Sample> message) {
            trial.receive(*message, Clock::now());
        });
    wait_for_subscription(*pub, nodes.executor);
    measure(mode, nodes.executor, trial, [&](std::unique_ptr<Sample> message) {
        const auto start = Clock::now();
        pub->publish(std::move(message));
        return start;
    });
}

}  // namespace

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try {
        std::cout << "mode,sample,delivery_ns,same_allocation\n";
        measure_generic();
        measure_typed(false);
        measure_typed(true);
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
