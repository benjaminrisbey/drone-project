// Betaflight's flight log format, "blackbox" (Betaflight's src/main/blackbox/; Cleanflight's
// "Blackbox Internals"): what Blackbox Explorer opens, and Betaflight's blackbox_decode reads.
//
// A log starts with text header lines, "H name:value\n", and then has binary frames, each a
// letter and its fields:
//   I  a main frame on its own: every field, whole
//   P  a main frame as the change from the frames before it
//   S  the "slow" fields, the flight mode and the like: written when they change
//   E  an event: logging resumed after frames were left out, the disarm, the end of the log
// The numbers are variable-byte: 7 bits a byte, the lowest first, the top bit set on every byte
// but the last. A signed one is zig-zagged first (0, -1, 1, -2 ... become 0, 1, 2, 3 ...), so a
// small negative number stays short. The header names every field's predictor (what it is
// written relative to) and encoding, so a reader needs nothing more; this uses only the simplest
// of Betaflight's: in an I frame the value itself, in a P frame the change from the last frame
// (the time from a straight line through the last two, the loop count not written at all: the
// reader adds the steps between two frames, which the header's "P interval" gives it).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <string_view>

namespace proto {

// One main frame: the fields Betaflight logs by default, in its names' order and its units.
struct BlackboxMain {
    // loopIteration: control steps since the log began. With a frame every N steps (the header's
    // "P interval:1/N"), a multiple of N.
    std::uint32_t iteration{};
    std::uint32_t time_us{}; // time: microseconds
    // axisP, axisI, axisD, axisF: the rate loop's terms, roll, pitch, yaw. 1000 is the mixer's
    // whole range (Betaflight's PID_MIXER_SCALING), so ours times 1000.
    std::array<std::int32_t, 3> p{};
    std::array<std::int32_t, 3> i{};
    std::array<std::int32_t, 3> d{};
    std::array<std::int32_t, 3> f{};
    // rcCommand: roll, pitch and yaw -500 .. 500 (the stick's share of full, times 500), and the
    // throttle 1000 .. 2000.
    std::array<std::int32_t, 4> rc_command{};
    // setpoint: the rates asked for, deg/s, roll, pitch, yaw; then the throttle, 0 .. 1000.
    std::array<std::int32_t, 4> setpoint{};
    std::int32_t vbat_cv{};                 // vbatLatest: the pack, in hundredths of a volt
    std::array<std::int32_t, 3> gyro{};     // gyroADC: deg/s, filtered, as the rate loop sees it
    std::array<std::int32_t, 3> gyro_raw{}; // gyroUnfilt: deg/s, before the filter
    std::array<std::int32_t, 3> acc{};      // accSmooth: kBlackboxAcc1G is 1 g
    std::array<std::int32_t, 4> motor{};    // motor: DShot's 48 .. 2047, or 0 for stopped
};

// The slow fields, Betaflight's.
struct BlackboxSlow {
    std::uint32_t flight_mode_flags{}; // kBlackboxArmMode, kBlackboxAngleMode, ...
    std::uint32_t state_flags{};
    std::uint32_t failsafe_phase{}; // kBlackboxFailsafe...
    bool rx_signal_received{};
    bool rx_flight_channels_valid{};
};

// flightModeFlags' bits. Since Betaflight 3.3 the field isn't its flight modes' flags, whatever
// its name: it is which of the mode "boxes" are on (rcModeActivationMask, a bit for each boxId_e
// of fc/rc_modes.h), and Blackbox Explorer names the bits by that list for the Betaflight
// version the log's header gives. These are 4.5's. (blackbox_decode still names them by the old
// flags: its ANGLE_MODE is the bit that means armed.)
inline constexpr std::uint32_t kBlackboxArmMode = 1U << 0U;      // BOXARM
inline constexpr std::uint32_t kBlackboxAngleMode = 1U << 1U;    // BOXANGLE
inline constexpr std::uint32_t kBlackboxFailsafeMode = 1U << 6U; // BOXFAILSAFE
inline constexpr std::uint32_t kBlackboxFailsafeIdle = 0;
inline constexpr std::uint32_t kBlackboxFailsafeRxLossDetected = 1;

// Why it disarmed (Betaflight's DISARM_REASON_...), for disarm events.
inline constexpr std::uint32_t kBlackboxDisarmFailsafe = 1;
inline constexpr std::uint32_t kBlackboxDisarmSwitch = 4;
inline constexpr std::uint32_t kBlackboxDisarmRunawayTakeoff = 6;

inline constexpr std::uint32_t kBlackboxIInterval = 32; // every 32nd main frame is an I frame
inline constexpr std::int32_t kBlackboxAcc1G = 2048;
// The most a frame of any kind takes: 36 fields of at most 5 bytes, and its letter.
inline constexpr std::size_t kBlackboxMaxFrame = 200;
// The most a "logging resumed" event takes: its letter, its number, and two numbers of at most
// 5 bytes.
inline constexpr std::size_t kBlackboxResumeEventMax = 12;

// Writes a log's header lines into a buffer. Nothing is written past its end: once a line
// doesn't fit, ok() is false and stays false.
class BlackboxHeader {
public:
    explicit BlackboxHeader(std::span<std::uint8_t> out) noexcept : out_{out} {}

    // The two lines every log starts with, which tell a reader where one begins, then how often
    // a frame is written (one main frame every `steps_a_frame` control steps: a reader works a
    // P frame's loop count out from that), then the field definitions of every frame this
    // writes. The rest is the caller's: the firmware, the board, the settings.
    void start(std::uint32_t steps_a_frame = 1) noexcept;

    void line(std::string_view name, std::string_view value) noexcept;
    void line(std::string_view name, std::int32_t value) noexcept;
    void line(std::string_view name, std::initializer_list<std::int32_t> values) noexcept;
    // The value as 0x and eight hex digits, as Betaflight writes gyro_scale.
    void line_hex(std::string_view name, std::uint32_t value) noexcept;

    [[nodiscard]] std::size_t size() const noexcept {
        return size_;
    }
    [[nodiscard]] bool ok() const noexcept {
        return ok_;
    }

private:
    void text(std::string_view s) noexcept;
    void number(std::int64_t n) noexcept;

    std::span<std::uint8_t> out_;
    std::size_t size_{};
    bool ok_{true};
};

// Encodes frames. Each call writes one whole frame into `out` and returns its size: 0, writing
// nothing, if `out` is shorter than kBlackboxMaxFrame.
class BlackboxEncoder {
public:
    // The next main frame is an I frame: at the start of a log, and after a frame that was
    // encoded but never reached the log, since the reader's history no longer matches ours.
    void reset() noexcept;

    std::size_t main(const BlackboxMain& frame, std::span<std::uint8_t> out) noexcept;
    static std::size_t slow(const BlackboxSlow& frame, std::span<std::uint8_t> out) noexcept;
    // "Logging resumed": main frames were left out before the one that comes next, whose loop
    // count and time these are. A reader takes a jump of 5000 steps or 10 seconds between two
    // main frames for damage, and Betaflight's decoder then reads no frame after it; this tells
    // it the jump was meant. Betaflight writes one when its logging is switched back on.
    static std::size_t resume_event(std::uint32_t iteration, std::uint32_t time_us,
                                    std::span<std::uint8_t> out) noexcept;
    static std::size_t disarm_event(std::uint32_t reason, std::span<std::uint8_t> out) noexcept;
    static std::size_t end_event(std::span<std::uint8_t> out) noexcept;

    static constexpr std::size_t kMainFields = 36;

private:
    std::array<std::int32_t, kMainFields> previous_{};
    std::array<std::int32_t, kMainFields> previous2_{};
    std::uint32_t count_{}; // main frames written since reset()
};

} // namespace proto
