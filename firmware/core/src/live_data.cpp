#include "fw/live_data.hpp"

#include <fc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace fw {

namespace {

// A value in tenths (of a degree, a degree a second, a percent), rounded and held inside what
// the field can carry.
std::int16_t tenths_i16(float value) noexcept {
    const float scaled = std::round(value * 10.0F);
    if (!(scaled == scaled)) { // NaN
        return 0;
    }
    return static_cast<std::int16_t>(std::clamp(scaled, -32768.0F, 32767.0F));
}

std::uint16_t tenths_u16(float value) noexcept {
    const float scaled = std::round(value * 10.0F);
    if (!(scaled == scaled)) {
        return 0;
    }
    return static_cast<std::uint16_t>(std::clamp(scaled, 0.0F, 65535.0F));
}

std::uint16_t saturate_u16(std::uint32_t value) noexcept {
    return static_cast<std::uint16_t>(std::min<std::uint32_t>(value, 65535U));
}

} // namespace

LiveArmBlock live_arm_block(fc::ArmBlock block) noexcept {
    switch (block) {
    case fc::ArmBlock::None:
        return LiveArmBlock::None;
    case fc::ArmBlock::NoLink:
        return LiveArmBlock::NoLink;
    case fc::ArmBlock::NotCalibrated:
        return LiveArmBlock::Calibrating;
    case fc::ArmBlock::SwitchOff:
        return LiveArmBlock::SwitchOff;
    case fc::ArmBlock::ThrottleHigh:
        return LiveArmBlock::ThrottleHigh;
    case fc::ArmBlock::SwitchNotCycled:
        return LiveArmBlock::SwitchNotCycled;
    case fc::ArmBlock::Tilted:
        return LiveArmBlock::Tilted;
    case fc::ArmBlock::SensorFault:
        return LiveArmBlock::SensorFault;
    case fc::ArmBlock::RunawayTakeoff:
        return LiveArmBlock::RunawayTakeoff;
    }
    return LiveArmBlock::NoLink; // can't happen: every reason is listed
}

LiveLog live_log(bool card, LogPlanner::State planner, LogFileWriter::State writer,
                 bool full) noexcept {
    if (!card) {
        return LiveLog::NoCard;
    }
    switch (writer) {
    case LogFileWriter::State::Preparing:
        return LiveLog::GettingReady;
    case LogFileWriter::State::Ready:
        return LiveLog::Ready;
    case LogFileWriter::State::Logging:
        return full ? LiveLog::Full : LiveLog::Logging;
    case LogFileWriter::State::Ending:
    case LogFileWriter::State::Done:
        return LiveLog::Finishing;
    case LogFileWriter::State::Failed:
        return LiveLog::Failed;
    case LogFileWriter::State::Off:
        break;
    }
    // The writer has nothing: either its place is still being found, or there is none.
    return planner == LogPlanner::State::Working ? LiveLog::GettingReady : LiveLog::Unusable;
}

void fill_from_state(const fc::State& state, LiveData& live) noexcept {
    constexpr float kDegPerRad = 180.0F / std::numbers::pi_v<float>;
    live.state = state.arm_state;
    live.arm_block = live_arm_block(state.arm_block);
    live.angle_mode = state.mode == fc::Mode::Angle;
    live.sensor_fault = state.imu_fault;
    const fc::Euler euler = fc::to_euler(state.attitude);
    live.attitude_deg = {.x = euler.roll_rad * kDegPerRad,
                         .y = euler.pitch_rad * kDegPerRad,
                         .z = euler.yaw_rad * kDegPerRad};
    live.gyro_dps = state.gyro_dps;
    live.rate_target_dps = state.rate_setpoint_dps;
    live.motors = state.motors.m;
}

void encode_live(const LiveData& live, proto::ByteWriter& out) noexcept {
    out.u32(live.time_ms);
    out.u8(static_cast<std::uint8_t>(live.state));
    out.u8(static_cast<std::uint8_t>(live.arm_block));
    std::uint8_t flags = 0;
    flags |= live.link_up ? 0x01U : 0U;
    flags |= live.angle_mode ? 0x02U : 0U;
    flags |= live.sensor_fault ? 0x04U : 0U;
    flags |= live.unsaved ? 0x08U : 0U;
    flags |= live.log == LiveLog::Logging ? 0x10U : 0U;
    out.u8(flags);
    for (const fc::Vec3& v : {live.attitude_deg, live.gyro_dps, live.rate_target_dps}) {
        out.i16(tenths_i16(v.x));
        out.i16(tenths_i16(v.y));
        out.i16(tenths_i16(v.z));
    }
    for (const float motor : live.motors) {
        out.u16(tenths_u16(motor * 100.0F));
    }
    out.u16(live.battery_mv);
    out.u16(saturate_u16(live.slowest_step_us));
    out.u16(saturate_u16(live.missed_steps));
    out.u8(static_cast<std::uint8_t>(live.log));
    out.u16(saturate_u16(live.log_frames_dropped));
    out.u16(saturate_u16(live.log_write_retries));
    out.u16(saturate_u16(live.card_starts));
    out.u16(saturate_u16(live.motor_frames_skipped));
    out.u16(saturate_u16(live.motor_restarts));
    const std::size_t count = std::min(live.channel_count, kLiveMaxChannels);
    out.u8(static_cast<std::uint8_t>(count));
    for (std::size_t i = 0; i < count; ++i) {
        out.u16(live.channels_us[i]);
    }
}

} // namespace fw
