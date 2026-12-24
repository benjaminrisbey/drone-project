#include "packets.hpp"

#include <fw/live_data.hpp>

#include <fc/quaternion.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <array>
#include <cstdint>
#include <numbers>
#include <vector>

namespace {

// LIVE's reply data inside an example packet: after the 8-byte header, before the checksum.
std::vector<std::uint8_t> data_of(const std::vector<std::uint8_t>& packet) {
    return {packet.begin() + 8, packet.end() - 1};
}

std::vector<std::uint8_t> encode(const fw::LiveData& live) {
    std::array<std::uint8_t, 128> buffer{};
    proto::ByteWriter w{buffer};
    fw::encode_live(live, w);
    REQUIRE(w.ok());
    return {buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(w.size())};
}

} // namespace

TEST_CASE("The armed example encodes as given") {
    fw::LiveData s;
    s.time_ms = 600000;
    s.state = fc::ArmState::Armed;
    s.arm_block = fw::LiveArmBlock::None;
    s.link_up = true;
    s.sensor_fault = true;
    s.unsaved = true;
    s.attitude_deg = {.x = -45.0F, .y = 30.5F, .z = -179.9F};
    s.gyro_dps = {.x = 250.0F, .y = -120.5F, .z = 5.0F};
    s.rate_target_dps = {.x = 300.0F, .y = -100.0F, .z = 0.0F};
    s.motors = {0.555F, 0.6F, 0.482F, 1.0F};
    s.battery_mv = 14800;
    s.slowest_step_us = 412;
    s.missed_steps = 3;
    s.log = fw::LiveLog::Logging; // which sets the "writing a flight log" flag too
    s.log_frames_dropped = 7;
    s.log_write_retries = 4;
    s.card_starts = 3;
    s.motor_frames_skipped = 2;
    s.motor_restarts = 1;
    CHECK(encode(s) == data_of(test::packet("live reply armed")));
}

TEST_CASE("The failsafe example encodes as given, with counts stopped at 65535") {
    fw::LiveData s;
    s.time_ms = 4294967295U;
    s.state = fc::ArmState::Failsafe;
    s.arm_block = fw::LiveArmBlock::None;
    s.angle_mode = true;
    s.motors = {0.3F, 0.3F, 0.3F, 0.3F};
    s.slowest_step_us = 1'000'000;
    s.missed_steps = 70'000;
    s.log = fw::LiveLog::Failed;
    s.log_frames_dropped = 70'000;
    s.log_write_retries = 70'000;
    s.card_starts = 70'000;
    s.motor_frames_skipped = 70'000;
    s.motor_restarts = 4'000'000'000U;
    s.channels_us[0] = 988;
    s.channel_count = 1;
    CHECK(encode(s) == data_of(test::packet("live reply failsafe")));
}

TEST_CASE("Live data takes the flight controller's state") {
    fc::State state;
    state.arm_state = fc::ArmState::Armed;
    state.arm_block = fc::ArmBlock::None;
    state.mode = fc::Mode::Acro;
    state.imu_fault = true;
    state.attitude = fc::from_euler({.roll_rad = std::numbers::pi_v<float> / 6.0F});
    state.gyro_dps = {.x = 1.0F, .y = 2.0F, .z = 3.0F};
    state.motors.m = {0.1F, 0.2F, 0.3F, 0.4F};
    fw::LiveData live;
    fw::fill_from_state(state, live);
    CHECK(live.state == fc::ArmState::Armed);
    CHECK(live.arm_block == fw::LiveArmBlock::None);
    CHECK_FALSE(live.angle_mode);
    CHECK(live.sensor_fault);
    CHECK_THAT(live.attitude_deg.x, Catch::Matchers::WithinAbs(30.0, 0.01));
    CHECK(live.gyro_dps.z == 3.0F);
    CHECK(live.motors[3] == 0.4F);
}

TEST_CASE("Why it won't arm goes on the link as the wiki numbers it") {
    // docs/firmware/3-settings-link.md, "Live data". 6, a tool talking, is the firmware's own.
    const auto [block, number] = GENERATE(table<fc::ArmBlock, int>({
        {fc::ArmBlock::None, 0},
        {fc::ArmBlock::NoLink, 1},
        {fc::ArmBlock::NotCalibrated, 2},
        {fc::ArmBlock::SwitchOff, 3},
        {fc::ArmBlock::ThrottleHigh, 4},
        {fc::ArmBlock::SwitchNotCycled, 5},
        {fc::ArmBlock::Tilted, 7},
        {fc::ArmBlock::SensorFault, 8},
        {fc::ArmBlock::RunawayTakeoff, 9},
    }));
    fc::State state;
    state.arm_block = block;
    fw::LiveData live;
    fw::fill_from_state(state, live);
    CHECK(static_cast<int>(live.arm_block) == number);
}

TEST_CASE("The \"writing a flight log\" flag is set only while the log's state is logging") {
    // Every state there is, the last of them (a full log) too.
    for (std::uint8_t state = 0; state <= static_cast<std::uint8_t>(fw::LiveLog::Full); ++state) {
        fw::LiveData s;
        s.log = static_cast<fw::LiveLog>(state);
        const std::vector<std::uint8_t> data = encode(s);
        CHECK(((data[6] & 0x10U) != 0) == (s.log == fw::LiveLog::Logging));
        CHECK(data[39] == state); // after the missed steps, before the four counts
    }
}

TEST_CASE("LIVE is 51 bytes and two more for each channel: 83 with all 16, as the wiki says") {
    // docs/protocols/3-msp.md gives the 83, and docs/firmware/3-settings-link.md the fields.
    fw::LiveData s;
    CHECK(encode(s).size() == 51);
    s.channel_count = 4;
    CHECK(encode(s).size() == 59);
    s.channel_count = fw::kLiveMaxChannels;
    CHECK(encode(s).size() == 83);
}

TEST_CASE("The flight log's state goes on the link as the wiki numbers it") {
    CHECK(static_cast<int>(fw::LiveLog::NoCard) == 0);
    CHECK(static_cast<int>(fw::LiveLog::GettingReady) == 1);
    CHECK(static_cast<int>(fw::LiveLog::Ready) == 2);
    CHECK(static_cast<int>(fw::LiveLog::Logging) == 3);
    CHECK(static_cast<int>(fw::LiveLog::Finishing) == 4);
    CHECK(static_cast<int>(fw::LiveLog::Unusable) == 5);
    CHECK(static_cast<int>(fw::LiveLog::Failed) == 6);
    CHECK(static_cast<int>(fw::LiveLog::Full) == 7);
}

TEST_CASE("A log that is full says so while it is being written, and at no other time") {
    using Planner = fw::LogPlanner::State;
    using Writer = fw::LogFileWriter::State;
    CHECK(fw::live_log(true, Planner::Done, Writer::Logging, true) == fw::LiveLog::Full);
    // Ended, it is finishing as any log is; and without a card there is nothing to be full.
    CHECK(fw::live_log(true, Planner::Done, Writer::Ending, true) == fw::LiveLog::Finishing);
    CHECK(fw::live_log(true, Planner::Done, Writer::Ready, true) == fw::LiveLog::Ready);
    CHECK(fw::live_log(false, Planner::Done, Writer::Logging, true) == fw::LiveLog::NoCard);
}

TEST_CASE("With no card's volume there is no log, whatever else") {
    using Planner = fw::LogPlanner::State;
    using Writer = fw::LogFileWriter::State;
    CHECK(fw::live_log(false, Planner::Idle, Writer::Off, false) == fw::LiveLog::NoCard);
    CHECK(fw::live_log(false, Planner::Working, Writer::Ready, false) == fw::LiveLog::NoCard);
}

TEST_CASE("The flight log's state follows the writer, once it has a log") {
    using Planner = fw::LogPlanner::State;
    using Writer = fw::LogFileWriter::State;
    const auto [writer, log] = GENERATE(table<Writer, fw::LiveLog>({
        {Writer::Preparing, fw::LiveLog::GettingReady},
        {Writer::Ready, fw::LiveLog::Ready},
        {Writer::Logging, fw::LiveLog::Logging},
        {Writer::Ending, fw::LiveLog::Finishing},
        {Writer::Done, fw::LiveLog::Finishing},
        {Writer::Failed, fw::LiveLog::Failed},
    }));
    CHECK(fw::live_log(true, Planner::Done, writer, false) == log);
    CHECK(fw::live_log(true, Planner::Idle, writer, false) == log);
}

TEST_CASE("With the writer off, the planner says whether a log is coming") {
    using Planner = fw::LogPlanner::State;
    using Writer = fw::LogFileWriter::State;
    CHECK(fw::live_log(true, Planner::Working, Writer::Off, false) == fw::LiveLog::GettingReady);
    // No plan, or a plan the writer couldn't take up: the card couldn't be read, or is full.
    CHECK(fw::live_log(true, Planner::Failed, Writer::Off, false) == fw::LiveLog::Unusable);
    CHECK(fw::live_log(true, Planner::Done, Writer::Off, false) == fw::LiveLog::Unusable);
    CHECK(fw::live_log(true, Planner::Idle, Writer::Off, false) == fw::LiveLog::Unusable);
}
