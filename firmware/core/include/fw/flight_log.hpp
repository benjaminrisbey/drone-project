// The flight log: from arming to disarming, a frame every so many control steps (every one at
// 1 kHz; one in eight at 8 kHz, which is still a thousand a second), in Betaflight's log format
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
    // The controller's config_version(): which settings these are.
    std::uint32_t config_version{};
};

// The step's main frame.
[[nodiscard]] proto::BlackboxMain flight_log_frame(std::uint32_t iteration,
                                                   const FlightLogStep& step) noexcept;

// Its slow fields: armed, the flight mode, failsafe and the link.
[[nodiscard]] proto::BlackboxSlow flight_log_slow(const FlightLogStep& step) noexcept;

// A log's header: how often a frame is written, the field definitions, the firmware and board,
// the settings in Betaflight's terms and units (its P, I and D, its rates, its filters'
// cut-offs), and last the battery as the log began.
void flight_log_header(proto::BlackboxHeader& header, const fc::Config& cfg,
                       std::string_view firmware_version, std::string_view board,
                       std::uint16_t battery_mv, std::uint32_t steps_a_frame = 1) noexcept;

class FlightLog {
public:
    // A main frame is written every `steps_a_frame` control steps (0 is taken as 1).
    FlightLog(LogFileWriter& writer, std::string_view firmware_version, std::string_view board,
              std::uint32_t steps_a_frame = 1) noexcept
        : writer_{writer}, firmware_version_{firmware_version}, board_{board},
          steps_a_frame_{steps_a_frame == 0 ? 1 : steps_a_frame} {}

    // Builds the next log's header, for settings `cfg`, which are the controller's
    // `config_version`. Three thousand characters of text: a tenth of a millisecond on the
    // H743, which is most of a control step at 8 kHz. So it is done ahead, between steps, while
    // disarmed, and the step that arms only copies it.
    void prepare(const fc::Config& cfg, std::uint32_t config_version) noexcept;
    // Whether the header prepare() built is for those settings.
    [[nodiscard]] bool prepared_for(std::uint32_t config_version) const noexcept {
        return header_size_ > 0 && header_version_ == config_version;
    }

    // Once every control step, after FlightController::update and the motors, with the settings
    // in use: arming begins a log, if the writer has one ready; armed, every steps_a_frame-th
    // step adds a frame; disarming ends it, with why. If the header wasn't prepared for these
    // settings, the step that arms builds it itself, and is that much longer.
    void step(const FlightLogStep& step, const fc::Config& cfg, std::uint32_t now_ms) noexcept;

    [[nodiscard]] bool logging() const noexcept {
        return logging_;
    }
    // Frames left out because the writer had no room: the card stalled for too long, or the
    // log is full. The first frame written after some were left out has a "logging resumed"
    // event before it, so that a reader takes the jump in the loop count and the time as meant.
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
    void main_frame(const FlightLogStep& step) noexcept;

    LogFileWriter& writer_;
    std::string_view firmware_version_;
    std::string_view board_;
    std::uint32_t steps_a_frame_;
    // The next log's header, all but the battery's line, and the settings it was built for.
    std::array<std::uint8_t, 3072> header_{};
    std::size_t header_size_{};
    std::uint32_t header_version_{};
    proto::BlackboxEncoder encoder_;
    std::array<std::uint8_t, proto::kBlackboxMaxFrame> frame_{};
    fc::ArmState last_state_{fc::ArmState::Disarmed};
    proto::BlackboxSlow last_slow_{};
    std::uint32_t iteration_{};
    std::uint32_t dropped_{};
    bool gap_{}; // frames have been left out since the last one written
    bool logging_{};
};

} // namespace fw
