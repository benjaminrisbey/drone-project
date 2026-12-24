// The firmware's side of the settings link (docs/firmware/3-settings-link.md): it answers the
// settings page's requests, one MSP packet in, one packet out.
//
// It knows nothing about the serial port or the flash: the firmware feeds it bytes, sends what it
// returns, and does what it asks through SettingsHost. So the unit tests can run it against the
// same example packets the settings page's tests use (firmware/tests/settings_link/packets.txt).
#pragma once

#include "fw/fat32.hpp"
#include "fw/fault_report.hpp"
#include "fw/live_data.hpp"
#include "fw/start_up.hpp"

#include <fc/flight_controller.hpp>
#include <proto/msp.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace fw {

// 2: LIVE's "why it won't arm" can be 7, tilted, 8, a sensor fault, or 9, disarmed by runaway
// takeoff prevention.
// 3: STARTUP, and LIVE's "why it won't arm" can be 10, a part that didn't start.
// 4: CALIBRATE.
// 5: STARTUP's parts can include bit 7, the clock, which an older page would stop on.
inline constexpr std::uint8_t kSettingsListVersion = 5;

inline constexpr std::uint16_t kMsgHello = 0x5000;
inline constexpr std::uint16_t kMsgLive = 0x5001;
inline constexpr std::uint16_t kMsgFault = 0x5002;
inline constexpr std::uint16_t kMsgStartUp = 0x5003;
inline constexpr std::uint16_t kMsgSetting = 0x5010;
inline constexpr std::uint16_t kMsgSet = 0x5011;
inline constexpr std::uint16_t kMsgSave = 0x5012;
inline constexpr std::uint16_t kMsgReset = 0x5013;
inline constexpr std::uint16_t kMsgMotors = 0x5020;
inline constexpr std::uint16_t kMsgDirection = 0x5021;
inline constexpr std::uint16_t kMsgCalibrate = 0x5022;
inline constexpr std::uint16_t kMsgLoader = 0x5030;
inline constexpr std::uint16_t kMsgLogs = 0x5040;
inline constexpr std::uint16_t kMsgLogRead = 0x5041;

// LOGS lists at most this many logs a reply, and LOG_READ sends at most this many bytes.
inline constexpr std::size_t kLogsPerReply = 12;
inline constexpr std::size_t kLogReadBytes = 120;
// Both replies must fit a packet: LOGS' count (u16), how many follow (u8) and eight bytes a log;
// LOG_READ's place (u32) and its bytes.
static_assert(2 + 1 + (kLogsPerReply * 8) <= proto::kMspMaxData);
static_assert(4 + kLogReadBytes <= proto::kMspMaxData);

// How a save is going, as the host tells it.
enum class SaveState : std::uint8_t {
    Idle,   // none is under way
    Busy,   // one is
    Stored, // it ended well
    Failed, // it ended badly: what is kept over a restart may be nothing at all
};

// How measuring the accelerometer's level offsets is going, as the host tells it, and the
// offsets once it is Done.
struct AccelCalibration {
    fc::AccelCalibrator::State state{fc::AccelCalibrator::State::Idle};
    fc::Vec3 offset_g{};
};

// CALIBRATE's reply, a byte: how the measurement ended.
enum class CalibrateResult : std::uint8_t {
    Measured = 0, // the offsets are in use, and angle mode's trims are 0: not saved yet
    Moved = 1,    // the quad turned or was knocked: nothing was changed
    NotLevel = 2, // the readings were too far from 1 g straight up: nothing was changed
};

// What the settings link needs from the rest of the firmware.
class SettingsHost {
public:
    SettingsHost(const SettingsHost&) = delete;
    SettingsHost& operator=(const SettingsHost&) = delete;
    SettingsHost(SettingsHost&&) = delete;
    SettingsHost& operator=(SettingsHost&&) = delete;

    // SET, SAVE, RESET, MOTORS, DIRECTION, CALIBRATE and LOADER are refused unless this is
    // true: disarmed, and not in failsafe. The link refuses them by itself while a save or a
    // calibration is under way.
    [[nodiscard]] virtual bool changes_allowed() const = 0;
    // The settings in use.
    [[nodiscard]] virtual const fc::Config& config() const = 0;
    // Use these settings from now on.
    virtual void apply(const fc::Config& cfg) = 0;
    // Start keeping these settings over a restart: storing them takes a second or two, and
    // nothing waits for it. Returns false if it couldn't be started. Only asked while
    // changes_allowed(), and with no save under way.
    virtual bool save(const fc::Config& cfg) = 0;
    // Moves the save on, and says how it is going. Stored and Failed are each given once. The
    // link asks from poll(), so as often as that is called.
    virtual SaveState save_state() = 0;
    // A sample of live data. `unsaved` is filled in by the link itself.
    [[nodiscard]] virtual LiveData live() const = 0;
    // What the fault handler wrote down before the restart that began this run, if the run before
    // ended in a fault.
    [[nodiscard]] virtual std::optional<FaultReport> fault() const = 0;
    // Which parts of the board didn't start, and what became of the saved settings.
    [[nodiscard]] virtual StartUp start_up() const = 0;
    // The motor test: spin the motors at these values (0 .. 1 each, in motor order) for a moment
    // (fw::MotorTest). Returns the values it will use. Only asked while changes_allowed().
    virtual std::array<float, 4> test_motors(const std::array<float, 4>& values) = 0;
    // DIRECTION: tell this motor's ESC (0 .. 3) to turn its normal way, or its reversed way, and
    // to keep it (fw::MotorDirection). Not at once: it takes a run of frames. Returns false,
    // having started nothing, if the board's outputs can't carry the command or a change is
    // still being sent. Only asked while changes_allowed(), and for a motor that exists.
    virtual bool set_motor_direction(std::size_t motor, bool reversed) = 0;
    // CALIBRATE: start measuring the accelerometer's level offsets (fc::AccelCalibrator), which
    // takes a second of readings with the quad standing level and still. Returns false, having
    // started nothing, if it can't measure now: no IMU, or its gyro has no bias yet to tell
    // "still" by. Only asked while changes_allowed().
    virtual bool start_accel_calibration() = 0;
    // How that measurement is going. The link asks from poll(), so as often as that is called,
    // and applies the offsets itself when it is Done.
    [[nodiscard]] virtual AccelCalibration accel_calibration() const = 0;
    // LOADER: stop being the firmware, and restart the chip into its own loader, which takes the
    // next program down the cable the settings link is on. Not at once: the reply has to go
    // first. Returns false, having done nothing, on a board with no such loader. Only asked
    // while changes_allowed().
    virtual bool restart_into_loader() = 0;

    // LOGS: the flight logs on the card (fw/fat32.hpp), from the `first`th in the card's order,
    // as many as fit in `out`; returns how many there are in all. Nothing if there is no card,
    // or it can't be read now: while armed, or while a log is being written.
    virtual std::optional<std::size_t> logs(std::size_t first, std::span<LogFile> out) = 0;
    // LOG_READ: log `number`'s bytes from `offset` into `out`; returns how many (0 from its end
    // on). Nothing if there is no such log, or the card can't be read now.
    virtual std::optional<std::size_t> read_log(std::uint32_t number, std::uint32_t offset,
                                                std::span<std::uint8_t> out) = 0;

protected:
    // Not virtual, and not public: a host is never deleted through a SettingsHost*, and a virtual
    // destructor would pull operator delete, and with it the heap, into the firmware.
    SettingsHost() = default;
    ~SettingsHost() = default;
};

class SettingsLink {
public:
    // `saved` is what is in flash now (or the defaults, if nothing is), so the link knows whether
    // the settings in use have been changed since.
    SettingsLink(SettingsHost& host, std::string_view firmware_version, std::string_view board_name,
                 const fc::Config& saved) noexcept;

    // Feeds in one byte from the serial port. When it completes a request, writes the answer
    // into `out` and returns its size; otherwise returns 0. `out` should hold
    // proto::kMspMaxPacket bytes.
    std::size_t on_byte(std::uint8_t byte, std::span<std::uint8_t> out) noexcept;

    // Answers one request (a packet that isn't a request gets no answer: returns 0). So does
    // a SAVE or a CALIBRATE that was started: its answer comes from poll(), when it has ended.
    std::size_t handle(const proto::MspPacket& request, std::span<std::uint8_t> out) noexcept;

    // Call it every time round the loop. It moves a save on, and when the save has ended it
    // writes SAVE's answer into `out` and returns its size. A calibration likewise: when it has
    // ended well, the offsets are put in use with angle mode's trims at 0, as Betaflight's
    // calibration leaves its trims (the offsets hold what the trims were set to make up for),
    // and CALIBRATE's answer says how it ended. Otherwise it returns 0.
    std::size_t poll(std::span<std::uint8_t> out) noexcept;

    // True from a SAVE that started until its answer has been given. Every change is refused
    // meanwhile, a second SAVE too.
    [[nodiscard]] bool saving() const noexcept {
        return saving_;
    }

    // True if the settings in use differ from the saved ones, or if the last save began and
    // failed: storing starts by erasing, so what was saved before it is gone.
    [[nodiscard]] bool unsaved() const noexcept;

    // True from a CALIBRATE that started until its answer has been given. Every change is
    // refused meanwhile.
    [[nodiscard]] bool calibrating() const noexcept {
        return calibrating_;
    }

    // Requests answered since start-up, so the firmware can tell a tool is talking.
    [[nodiscard]] std::uint32_t requests() const noexcept {
        return requests_;
    }

private:
    // Each returns false to refuse.
    bool hello(proto::ByteWriter& reply) const noexcept;
    bool live(proto::ByteWriter& reply) const noexcept;
    bool fault(proto::ByteWriter& reply) const noexcept;
    bool start_up(proto::ByteWriter& reply) const noexcept;
    bool setting(proto::ByteReader& request, proto::ByteWriter& reply) const noexcept;
    bool set(proto::ByteReader& request, proto::ByteWriter& reply) noexcept;
    bool start_save() noexcept;
    bool reset() noexcept;
    bool motors(proto::ByteReader& request, proto::ByteWriter& reply) noexcept;
    bool direction(proto::ByteReader& request, proto::ByteWriter& reply) noexcept;
    bool start_calibration() noexcept;
    std::size_t end_calibration(std::span<std::uint8_t> out) noexcept;
    bool loader() noexcept;
    bool logs(proto::ByteReader& request, proto::ByteWriter& reply) noexcept;
    bool log_read(proto::ByteReader& request, proto::ByteWriter& reply) noexcept;
    // The host's changes_allowed(), and no save or calibration under way.
    [[nodiscard]] bool changes_allowed() const noexcept;

    SettingsHost& host_;
    std::string_view firmware_version_;
    std::string_view board_name_;
    fc::Config saved_;
    bool saving_{false};
    fc::Config being_saved_{}; // what the save under way is storing
    bool save_lost_{false};    // the last save began and failed: flash no longer holds saved_
    bool calibrating_{false};
    proto::MspParser parser_;
    std::uint32_t requests_{};
};

} // namespace fw
