// DShot, the digital protocol from the flight controller to the ESC (docs/protocols/2-dshot.md).
//
// A frame is 16 bits, most significant first: an 11-bit value, a telemetry-request bit, and a
// 4-bit checksum. Values 1 to 47 are commands (beeps, direction...), 0 stops the motor, and
// 48 .. 2047 are throttle. Each bit is a pulse in a fixed-length slot: a long pulse (3/4 of the
// slot) is a 1, a short one (3/8) is a 0. DShot600 sends 600 000 slots a second.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace proto {

inline constexpr std::uint16_t kDshotStop = 0;
inline constexpr std::uint16_t kDshotThrottleMin = 48;
inline constexpr std::uint16_t kDshotThrottleMax = 2047;
// The commands this firmware sends. An ESC acts on one only while its motor is stopped, and only
// once the same one has come several times in a row (six, for the AM32 firmware on our ESC; we
// send ten, as Betaflight does), so that a single damaged frame can't change a setting. They are
// sent with the telemetry bit set: BLHeli_S ignores a command without it.
inline constexpr std::uint16_t kDshotCommandMax = 47;
// A beep from the motor itself, the first of the ESC's five beacon tones: the lost-model finder.
// Only this changes no setting, so an ESC plays it at once, on one frame (AM32: "beacons: go on
// right away").
inline constexpr std::uint16_t kDshotBeacon1 = 1;
// Which way the motor turns from now on: the ESC's normal way, or the other. DShot's own list
// calls these "spin direction 1" and "2". (Its 20 and 21 turn a motor round for the moment,
// and AM32 never stores those.)
inline constexpr std::uint16_t kDshotSpinNormal = 7;
inline constexpr std::uint16_t kDshotSpinReversed = 8;
// Keep the settings, the direction among them, over a power cut.
inline constexpr std::uint16_t kDshotSaveSettings = 12;
inline constexpr std::size_t kDshotBits = 16;

// The frame for an 11-bit value. Values above 2047 are held at 2047.
[[nodiscard]] constexpr std::uint16_t dshot_frame(std::uint16_t value,
                                                  bool telemetry = false) noexcept {
    value = std::min(value, kDshotThrottleMax);
    // 12 bits: the value, then the telemetry bit. The checksum is its three 4-bit pieces XORed.
    const std::uint32_t packet = (std::uint32_t{value} << 1U) | (telemetry ? 1U : 0U);
    const std::uint32_t checksum = (packet ^ (packet >> 4U) ^ (packet >> 8U)) & 0xFU;
    return static_cast<std::uint16_t>((packet << 4U) | checksum);
}

// The value for a motor command, 0 .. 1: 0 stops the motor; anything above it is throttle, from
// 48 (just spinning) up to 2047. Out-of-range commands are clamped; NaN stops the motor.
[[nodiscard]] constexpr std::uint16_t dshot_throttle(float command) noexcept {
    if (!(command > 0.0F)) { // also true for NaN
        return kDshotStop;
    }
    if (command >= 1.0F) {
        return kDshotThrottleMax;
    }
    const auto span = static_cast<float>(kDshotThrottleMax - kDshotThrottleMin);
    const float value = static_cast<float>(kDshotThrottleMin) + (command * span);
    // Adding 0.5 and cutting off the fraction rounds to the nearest, as the value here is never
    // negative. (std::lround would also do, but it can't run while compiling until C++23, so
    // clang-tidy's advice to use it is turned off for this line.)
    return static_cast<std::uint16_t>(value + 0.5F); // NOLINT(bugprone-incorrect-roundings)
}

// Timer counts for one bit slot and its two pulse widths, for a timer counting at `timer_hz`.
struct DshotTiming {
    std::uint32_t period{}; // the slot: the timer's auto-reload value + 1
    std::uint32_t one{};    // a 1's pulse: 3/4 of the slot
    std::uint32_t zero{};   // a 0's pulse: 3/8 of the slot
};

// `kbaud` is the DShot speed: 150, 300, 600 or 1200.
[[nodiscard]] constexpr DshotTiming dshot_timing(std::uint32_t timer_hz,
                                                 std::uint32_t kbaud) noexcept {
    const std::uint32_t period = timer_hz / (kbaud * 1000U);
    return {.period = period, .one = (period * 3U) / 4U, .zero = (period * 3U) / 8U};
}

// Writes a frame's 16 pulse widths into `out`, one every `stride` entries, starting at out[0]:
// with stride 4, four motors' frames interleave for a timer's DMA burst. Returns false (and
// writes nothing) if `out` is too short.
template <typename T>
constexpr bool dshot_pulses(std::uint16_t frame, const DshotTiming& timing, std::span<T> out,
                            std::size_t stride = 1) noexcept {
    if (stride == 0 || out.size() < ((kDshotBits - 1) * stride) + 1) {
        return false;
    }
    for (std::size_t bit = 0; bit < kDshotBits; ++bit) {
        const bool one = (frame & (0x8000U >> bit)) != 0;
        out[bit * stride] = static_cast<T>(one ? timing.one : timing.zero);
    }
    return true;
}

} // namespace proto
