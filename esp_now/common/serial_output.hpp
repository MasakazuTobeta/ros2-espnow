#pragma once
#include "spinel.hpp"
#include <deque>

namespace bridge {
class SerialOutput {
public:
    bool empty() const { return frames_.empty(); }
    bool push(const Bytes &data)
    {
        if (data.empty()) return false;
        // The host permits one outstanding transaction; reserve its reply slot.
        const size_t limit = (data.front() & 15) ? 32 : 31;
        if (frames_.size() >= limit) return false;
        if (data.front() & 15)
            frames_.insert(frames_.begin() + (offset_ ? 1 : 0), hdlc(data));
        else frames_.push_back(hdlc(data));
        return true;
    }
    template<class Writer> bool write(Writer writer)
    {
        if (empty()) return false;
        auto &frame = frames_.front();
        auto count = writer(frame.data() + offset_, frame.size() - offset_);
        if (count > 0) offset_ += count;
        if (offset_ == frame.size()) { frames_.pop_front(); offset_ = 0; }
        return count > 0;
    }
private:
    std::deque<Bytes> frames_;
    size_t offset_ = 0;
};
}
