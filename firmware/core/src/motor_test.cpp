#include "fw/motor_test.hpp"

#include <algorithm>
#include <cstddef>
#include <utility>

namespace fw {

std::array<float, 4> MotorTest::request(const std::array<float, 4>& values,
                                        std::uint32_t now_ms) noexcept {
    for (std::size_t i = 0; i < values.size(); ++i) {
        // NaN fails the comparison, so it becomes 0 too.
        values_[i] = values[i] > 0.0F ? std::min(values[i], kMax) : 0.0F;
    }
    requested_ms_ = now_ms;
    running_ = true;
    return values_;
}

void MotorTest::stop() noexcept {
    running_ = false;
}

std::optional<std::array<float, 4>> MotorTest::commands(std::uint32_t now_ms,
                                                        bool disarmed) noexcept {
    // The request's age, as a signed number so that it is right across the millisecond count's
    // wrap, and so that a request stamped a moment after `now_ms` (it arrived during this pass of
    // the loop) counts as new rather than as 49 days old.
    const auto age_ms = static_cast<std::int32_t>(now_ms - requested_ms_);
    if (!disarmed || std::cmp_greater_equal(age_ms, kHoldMs)) {
        running_ = false;
    }
    if (!running_) {
        return std::nullopt;
    }
    return values_;
}

} // namespace fw
