#pragma once
#include "guard_waitable.hpp"
#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <fcntl.h>
#include <functional>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <thread>
#include <unistd.h>

namespace host {
// The helper thread observes readiness. Only the executor callback performs I/O.
class SerialEvents : public GuardWaitable {
public:
    explicit SerialEvents(std::function<void()> process) : process_(std::move(process))
    {
        if (pipe2(control_, O_NONBLOCK | O_CLOEXEC))
            throw std::runtime_error("Cannot create USB monitor control pipe");
    }
    ~SerialEvents() override
    {
        stop();
        close(control_[0]);
        close(control_[1]);
    }
    void watch(int descriptor)
    {
        stop();
        if (descriptor < 0) return;
        writing_ = false;
        stopping_ = false;
        thread_ = std::thread([this, descriptor]() { monitor(descriptor); });
    }
    void stop()
    {
        stopping_ = true;
        uint8_t byte = 1;
        (void)write(control_[1], &byte, 1);
        consumed();
        if (thread_.joinable()) thread_.join();
        uint8_t buffer[64];
        while (read(control_[0], buffer, sizeof(buffer)) > 0) {}
    }
    void writing(bool enabled)
    {
        if (writing_.exchange(enabled) == enabled) return;
        uint8_t byte = 1;
        (void)write(control_[1], &byte, 1);
    }
    void notify() { guard_.trigger(); }
    void consumed()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_ = false;
        condition_.notify_all();
    }
    std::shared_ptr<void> take_data() override { return token_; }
private:
    void add(rcl_wait_set_t &set) override
    {
        if (rcl_wait_set_add_guard_condition(&set, &guard_.get_rcl_guard_condition(), nullptr) != RCL_RET_OK)
            throw std::runtime_error("Cannot add USB guard condition");
        // Another ready ROS entity can be selected first and consume the wakeup.
        if (pending_) notify();
    }
    bool ready(const rcl_wait_set_t &) override { return pending_; }
    void process(const std::shared_ptr<void> &) override
    {
        process_();
        consumed();
    }
    void monitor(int descriptor)
    {
        while (!stopping_) {
            pollfd ports[] = {{descriptor, short(POLLIN | (writing_ ? POLLOUT : 0)), 0},
                              {control_[0], POLLIN, 0}};
            auto result = poll(ports, 2, -1);
            if (result < 0 && errno == EINTR) continue;
            if (stopping_) return;
            if (ports[1].revents) {
                uint8_t buffer[64];
                while (read(control_[0], buffer, sizeof(buffer)) > 0) {}
                continue;
            }
            std::unique_lock<std::mutex> lock(mutex_);
            pending_ = true;
            try { notify(); }
            catch (const std::exception &) { return; }
            condition_.wait(lock, [this]() { return !pending_ || stopping_; });
        }
    }
    std::shared_ptr<void> token_ = std::make_shared<int>(0);
    int control_[2];
    std::thread thread_;
    std::atomic<bool> stopping_{true}, writing_{false};
    std::mutex mutex_;
    std::condition_variable condition_;
    std::atomic<bool> pending_{false};
    std::function<void()> process_;
};
}
