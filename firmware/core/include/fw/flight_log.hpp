// The flight log: from arming to disarming, every control step, in Betaflight's log format
// (proto/blackbox.hpp), so Blackbox Explorer opens it; one file a flight on the microSD card
// (fw/fat32.hpp). The same fields Betaflight logs by default, in its units and on its axes:
// its z axis points up where ours points down, and its y left where ours points right, so pitch
// and yaw rates and pushes change sign, as do the accelerometer's y and z; and its yaw stick
// reads negative to the right. Logs of the two firmwares then read alike, for comparing tunes.
#pragma once

#include "fw/fat32.hpp"

#include <fc/flight_controller.hpp>
#include <proto/blackbox.hpp>

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

namespace fw {

// What one control step saw and did.
struct FlightLogStep {
    std::uint32_t time_us{};
    const fc::State* state{};
    const fc::RcInput* rc{};
    std::array<float, 4> motors{}; // as sent: the flight controller's, 0 .. 1
    std::uint16_t battery_mv{};
    bool link_ok{};
};

// The step's main frame.
[[nodiscard]] proto::BlackboxMain flight_log_frame(std::uint32_t iteration,
                                                   const FlightLogStep& step) noexcept;

// Its slow fields: the flight mode, failsafe and the link.
[[nodiscard]] proto::BlackboxSlow flight_log_slow(const FlightLogStep& step) noexcept;

// A log's header: the field definitions, the firmware and board, and the settings in Betaflight's
// terms and units (its P, I and D, its rates, its filters' cut-offs).
void flight_log_header(proto::BlackboxHeader& header, const fc::Config& cfg,
                       std::string_view firmware_version, std::string_view board,
                       std::uint16_t battery_mv) noexcept;

class FlightLog {
public:
    FlightLog(LogFileWriter& writer, std::string_view firmware_version,
              std::string_view board) noexcept
        : writer_{writer}, firmware_version_{firmware_version}, board_{board} {}

    // Once every control step, after FlightController::update and the motors, with the settings
    // in use: arming begins a log, if the writer has one ready; each armed step adds a frame;
    // disarming ends it, with why.
    void step(const FlightLogStep& step, const fc::Config& cfg, std::uint32_t now_ms) noexcept;

    [[nodiscard]] bool logging() const noexcept {
        return logging_;
    }
    // Frames left out because the writer had no room: the card stalled for too long, or the
    // log is full.
    [[nodiscard]] std::uint32_t dropped() const noexcept {
        return dropped_;
    }
    // Whether the log being written has used up its room on the card: no frame fits any more,
    // and each from here on is left out. It is still ended, as any log is, on disarming.
    [[nodiscard]] bool full() const noexcept {
        return writer_.state() == LogFileWriter::State::Logging &&
               writer_.file_room() < proto::kBlackboxMaxFrame;
    }

private:
    bool put(std::span<const std::uint8_t> bytes) noexcept;

    LogFileWriter& writer_;
    std::string_view firmware_version_;
    std::string_view board_;
    proto::BlackboxEncoder encoder_;
    std::array<std::uint8_t, proto::kBlackboxMaxFrame> frame_{};
    fc::ArmState last_state_{fc::ArmState::Disarmed};
    proto::BlackboxSlow last_slow_{};
    std::uint32_t iteration_{};
    std::uint32_t dropped_{};
    bool logging_{};
};

} // namespace fw
