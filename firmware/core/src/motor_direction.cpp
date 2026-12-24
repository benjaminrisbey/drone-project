#include "fw/motor_direction.hpp"

#include <proto/dshot.hpp>

namespace fw {

bool MotorDirection::start(std::size_t motor, bool reversed) noexcept {
    if (motor >= kMotors) {
        return false;
    }
    if (busy_) {
        return motor == motor_ && reversed == reversed_;
    }
    motor_ = motor;
    reversed_ = reversed;
    step_ = 0;
    frame_sent_ = false; // its first frame goes on the next step, whatever the time
    busy_ = true;
    return true;
}

void MotorDirection::stop() noexcept {
    busy_ = false;
}

std::optional<MotorDirection::Output> MotorDirection::next(bool disarmed,
                                                           std::uint32_t now_us) noexcept {
    if (!disarmed) {
        busy_ = false;
    }
    if (!busy_) {
        return std::nullopt;
    }
    // Unsigned, so the count of microseconds running out and starting again changes nothing.
    if (frame_sent_ && now_us - frame_us_ < kFrameGapUs) {
        return Output{.motor = motor_, .command = proto::kDshotStop, .send = false};
    }
    frame_sent_ = true;
    frame_us_ = now_us;
    const std::uint32_t step = step_;
    step_ = step_ + 1;
    constexpr std::uint32_t kDirectionEnd = kSettleSteps + kRepeats;
    constexpr std::uint32_t kSaveEnd = kDirectionEnd + kRepeats;
    constexpr std::uint32_t kEnd = kSaveEnd + kRestSteps;
    if (step_ >= kEnd) {
        busy_ = false; // this step is the last
    }
    Output out{.motor = motor_, .command = proto::kDshotStop};
    if (step >= kSettleSteps && step < kDirectionEnd) {
        out.command = reversed_ ? proto::kDshotSpinReversed : proto::kDshotSpinNormal;
    } else if (step >= kDirectionEnd && step < kSaveEnd) {
        out.command = proto::kDshotSaveSettings;
    }
    return out;
}

} // namespace fw
