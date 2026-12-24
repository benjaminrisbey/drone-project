#include "fw/battery.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace fw {

void BatteryMeter::add(float pin_volts) noexcept {
    if (!(pin_volts >= 0.0F) || std::isinf(pin_volts)) { // NaN fails the comparison too
        return;
    }
    const float volts = pin_volts * scale_;
    volts_ = any_ ? volts_ + ((volts - volts_) * kNewShare) : volts;
    any_ = true;
}

std::uint16_t BatteryMeter::millivolts() const noexcept {
    const float millivolts = std::round(volts_ * 1000.0F);
    return static_cast<std::uint16_t>(std::clamp(millivolts, 0.0F, 65535.0F));
}

void SupplyMeter::add(float volts) noexcept {
    const bool believed = volts >= kLeast && volts <= kMost; // false for NaN too
    if (!believed) {
        return;
    }
    volts_ = any_ ? volts_ + ((volts - volts_) * kNewShare) : volts;
    any_ = true;
}

std::optional<float> SupplyMeter::volts() const noexcept {
    return any_ ? std::optional<float>{volts_} : std::nullopt;
}

void BatteryReadings::reset() noexcept {
    meter_ = BatteryMeter{scale_};
    supply_ = SupplyMeter{};
    reading_.reset();
    asked_ms_ = 0;
    last_ms_ = 0;
    count_ = 0;
    failed_ = 0;
    fresh_ = false;
}

void BatteryReadings::poll(std::uint32_t now_ms) noexcept {
    if (reading_) {
        if (const auto value = converter_.result()) {
            if (*reading_ == BatteryConverter::Input::Reference) {
                supply_.add(*value);
            } else if (const auto supply = supply_.volts()) {
                meter_.add(*value * *supply);
                last_ms_ = now_ms;
                fresh_ = true;
            }
            reading_.reset();
        } else if (now_ms - asked_ms_ > kGiveUpMs) {
            // It never will come. Given up, and the next is asked for on a later pass: the
            // converter may be none the worse.
            converter_.abandon();
            reading_.reset();
            ++failed_;
        }
    } else if (now_ms - asked_ms_ >= kEveryMs) {
        // The time is kept whether or not it began, so that a converter that refuses is asked
        // again in 10 ms, not on every pass.
        asked_ms_ = now_ms;
        const bool reference = (count_ % kReferenceEvery) == kReferenceEvery - 1U;
        const auto input =
            reference ? BatteryConverter::Input::Reference : BatteryConverter::Input::Battery;
        if (converter_.start(input)) {
            reading_ = input;
            ++count_;
        } else {
            ++failed_;
        }
    }

    if (fresh_ && now_ms - last_ms_ >= kStaleMs) {
        // Too old to show. The next reading is taken whole, not smoothed into this one.
        fresh_ = false;
        meter_ = BatteryMeter{scale_};
    }
}

namespace {

// Betaflight's isVoltageFromBattery(): a single cell's voltage, or more than two empty cells'.
// Below 3 V, or between 4.3 and 6, it is taken for USB's few volts, or none.
bool from_a_pack(float mv) noexcept {
    const auto least = static_cast<float>(BatteryGauge::kNotPresentMv);
    return (mv >= least && mv <= static_cast<float>(BatteryGauge::kCellFullMv)) ||
           mv > 2.0F * least;
}

} // namespace

void BatteryGauge::update(std::uint16_t pack_mv, std::uint32_t now_ms) noexcept {
    if (pack_mv == 0) {
        mv_ = 0.0F;
        any_ = false; // the next reading is taken whole
        return;
    }
    const auto reading = static_cast<float>(pack_mv);
    if (!any_) {
        mv_ = reading;
        steady_mv_ = reading;
        steady_since_ms_ = now_ms;
        any_ = true;
    } else {
        const float dt = static_cast<float>(now_ms - last_ms_) * 1e-3F;
        const float rc = 1.0F / (2.0F * std::numbers::pi_v<float> * kCutoffHz);
        mv_ += (reading - mv_) * (dt / (rc + dt));
    }
    last_ms_ = now_ms;

    if (std::fabs(mv_ - steady_mv_) > kSteadyMv) {
        steady_mv_ = mv_;
        steady_since_ms_ = now_ms;
    }
    if (now_ms - steady_since_ms_ < kSteadyMs) {
        return;
    }
    if (cells_ == 0 && from_a_pack(mv_)) {
        const std::uint32_t counted = (static_cast<std::uint32_t>(mv_) / kCellFullMv) + 1U;
        cells_ = pack_cells_ != 0
                     ? pack_cells_
                     : static_cast<std::uint8_t>(std::min<std::uint32_t>(counted, kMostCells));
    } else if (cells_ != 0 && !from_a_pack(mv_)) {
        cells_ = 0;
    }
}

std::uint32_t BatteryGauge::millivolts() const noexcept {
    return static_cast<std::uint32_t>(std::lround(mv_));
}

std::uint8_t BatteryGauge::cells() const noexcept {
    return cells_;
}

std::uint8_t BatteryGauge::percent() const noexcept {
    if (cells_ == 0) {
        return 0;
    }
    const auto cells = static_cast<float>(cells_);
    const float empty = static_cast<float>(kCellEmptyMv) * cells;
    const float full = static_cast<float>(kCellFullMv) * cells;
    const float share = std::clamp((mv_ - empty) / (full - empty), 0.0F, 1.0F);
    return static_cast<std::uint8_t>(share * 100.0F); // whole per cents, rounded down
}

} // namespace fw
