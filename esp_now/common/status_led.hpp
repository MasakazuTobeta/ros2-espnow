#pragma once
#include <cstdint>

namespace bridge {
class StatusLed {
public:
    bool heartbeat_due(uint64_t now_ms)
    {
        if (now_ms - last_heartbeat_ < 500) return false;
        last_heartbeat_ = now_ms;
        return true;
    }
    uint64_t next_deadline() const { return last_heartbeat_ + 500; }
    bool toggle()
    {
        on_ = !on_;
        return on_;
    }
private:
    bool on_ = true;
    uint64_t last_heartbeat_ = 0;
};
}
