// One sample of live data for the settings page: what the LIVE message's reply carries
// (docs/firmware/3-settings-link.md, "Live data"). Built from the flight controller's State and
// what the firmware measured around it.
#pragma once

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
    StartUpFault = 10,  // a part it can't fly without didn't start (fw/start_up.hpp): the
                        // firmware's own too, and nothing but a restart ends it
};

// fc::ArmBlock's reason as the link numbers it.
[[nodiscard]] LiveArmBlock live_arm_block(fc::ArmBlock block) noexcept;

inline constexpr std::size_t kLiveMaxChannels = 16;

struct LiveData {
    std::uint32_t time_ms{};
    fc::ArmState state{fc::ArmState::Disarmed};
    LiveArmBlock arm_block{LiveArmBlock::NoLink};
    bool link_up{};
    bool angle_mode{};
    bool sensor_fault{};
    bool unsaved{};
    bool logging{};          // a flight log is being written
    fc::Vec3 attitude_deg{}; // roll, pitch, yaw
    fc::Vec3 gyro_dps{};
    fc::Vec3 rate_target_dps{};
    std::array<float, 4> motors{}; // 0 .. 1
    std::uint16_t battery_mv{};
    std::uint32_t slowest_step_us{};
    std::uint32_t missed_steps{};
    std::array<std::uint16_t, kLiveMaxChannels> channels_us{};
    std::size_t channel_count{};
};

// What the flight controller's state says, into `live`: state, why it won't arm, mode, sensor
// fault, attitude, gyro, rate targets and motors. The rest is left as it was.
void fill_from_state(const fc::State& state, LiveData& live) noexcept;

// LIVE's reply data.
void encode_live(const LiveData& live, proto::ByteWriter& out) noexcept;

} // namespace fw
