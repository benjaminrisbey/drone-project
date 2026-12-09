#include "sim/rate_counter.hpp"

namespace sim {

void RateCounter::add(int events, float seconds) {
    events_ += events;
    seconds_ += seconds;
    if (seconds_ >= 1.0F) {
        rate_ = static_cast<float>(events_) / seconds_;
        events_ = 0;
        seconds_ = 0.0F;
    }
}

float RateCounter::rate() const {
    return rate_;
}

} // namespace sim
