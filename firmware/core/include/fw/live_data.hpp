// One sample of live data for the settings page: what the LIVE message's reply carries
// (docs/firmware/3-settings-link.md, "Live data"). Built from the flight controller's State and
// what the firmware measured around it.
#pragma once

#include "fw/fat32.hpp"

#include <fc/flight_controller.hpp>
#include <proto/bytes.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace fw {

// Why it won't arm, as the link numbers it: fc::ArmBlock's reasons, plus two of the firmware's own.
enum class LiveArmBlock : std::uint8_t {
    None = 0,
    NoLink = 1,
    Calibrating = 2,
    SwitchOff = 3,
    ThrottleHigh = 4,
    SwitchNotCycled = 5,
    ToolTalking = 6, // a request came over the settings link in the last 2 s
    Tilted = 7,
    SensorFault = 8,
    RunawayTakeoff = 9, // disarmed by runaway takeoff prevention: switch ARM off
    StartUpFault = 10,  // how it started stops it (fw::StartUp::blocks_arming): a part it can't
                        // fly without didn't start, which only a restart ends, or its saved
                        // settings were lost, which a save ends. The firmware's own, too
};

// fc::ArmBlock's reason as the link numbers it.
[[nodiscard]] LiveArmBlock live_arm_block(fc::ArmBlock block) noexcept;

// Where the flight log is, as the link numbers it.
enum class LiveLog : std::uint8_t {
    NoCard = 0,       // no card, or no FAT32 volume on it
    GettingReady = 1, // the next log's place on the card is being found: arming now flies
                      // without a log
    Ready = 2,        // arming starts a log
    Logging = 3,      // a log is being written
    Finishing = 4,    // disarmed: what is left of the log is being written
    Unusable = 5,     // the card couldn't be read, or has no room for a log: none until a restart
    Failed = 6,       // the card failed while a log was being written, and that log has
                      // ended: the next is got ready once disarmed
    Full = 7,         // the log being written has used up its room on the card, and takes no
                      // more frames: the next is got ready once disarmed
};

// Where the log is, from where its parts are: whether a card's volume was found, the planner of
// the next log, the writer, and whether the log being written is full (FlightLog::full()).
[[nodiscard]] LiveLog live_log(bool card, LogPlanner::State planner, LogFileWriter::State writer,
                               bool full) noexcept;

inline constexpr std::size_t kLiveMaxChannels = 16;

struct LiveData {
    std::uint32_t time_ms{};
    fc::ArmState state{fc::ArmState::Disarmed};
    LiveArmBlock arm_block{LiveArmBlock::NoLink};
    bool link_up{};
    bool angle_mode{};
    bool sensor_fault{};
    bool unsaved{};
    LiveLog log{LiveLog::NoCard}; // the "writing a flight log" flag is this, when it is Logging
    fc::Vec3 attitude_deg{};      // roll, pitch, yaw
    fc::Vec3 gyro_dps{};
    fc::Vec3 rate_target_dps{};
    std::array<float, 4> motors{}; // 0 .. 1
    std::uint16_t battery_mv{};
    std::uint32_t slowest_step_us{};
    std::uint32_t missed_steps{};
    // Of the log being written, or the last one: frames left out because the card was too slow
    // to make room for them, or had failed.
    std::uint32_t log_frames_dropped{};
    // Of the same log: writes sent to the card again because it didn't take them.
    std::uint32_t log_write_retries{};
    // Times the card has been started again since start-up: it had stopped answering, or
    // wasn't in.
    std::uint32_t card_starts{};
    // The motor outputs' two counts (hal/motors.hpp): frames skipped because the one before was
    // still going out, and times the outputs were started afresh because one never finished.
    std::uint32_t motor_frames_skipped{};
    std::uint32_t motor_restarts{};
    std::array<std::uint16_t, kLiveMaxChannels> channels_us{};
    std::size_t channel_count{};
};

// What the flight controller's state says, into `live`: state, why it won't arm, mode, sensor
// fault, attitude, gyro, rate targets and motors. The rest is left as it was.
void fill_from_state(const fc::State& state, LiveData& live) noexcept;

// LIVE's reply data.
void encode_live(const LiveData& live, proto::ByteWriter& out) noexcept;

} // namespace fw
