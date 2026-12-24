// The firmware's side of the settings link, against the example packets the settings page's
// tests use (firmware/tests/settings_link/packets.txt).

#include "packets.hpp"

#include <fw/fault_report.hpp>
#include <fw/live_data.hpp>
#include <fw/motor_test.hpp>
#include <fw/settings.hpp>
#include <fw/settings_link.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace {

class FakeHost final : public fw::SettingsHost {
public:
    [[nodiscard]] bool changes_allowed() const override {
        return disarmed;
    }
    [[nodiscard]] const fc::Config& config() const override {
        return cfg;
    }
    void apply(const fc::Config& c) override {
        cfg = c;
        ++applied;
    }
    bool save(const fc::Config& c) override {
        ++save_requests;
        if (!save_starts) {
            return false;
        }
        storing = c;
        save_under_way = true;
        return true;
    }
    // A save ends, well or badly, once the test has let it: until then it is busy.
    fw::SaveState save_state() override {
        if (!save_under_way) {
            return fw::SaveState::Idle;
        }
        if (save_steps_left > 0) {
            --save_steps_left;
            return fw::SaveState::Busy;
        }
        save_under_way = false;
        if (!save_works) {
            return fw::SaveState::Failed;
        }
        stored = storing;
        ++saves;
        return fw::SaveState::Stored;
    }
    [[nodiscard]] fw::LiveData live() const override {
        return sample;
    }
    [[nodiscard]] std::optional<fw::FaultReport> fault() const override {
        return fault_report;
    }
    [[nodiscard]] fw::StartUp start_up() const override {
        return started;
    }
    std::array<float, 4> test_motors(const std::array<float, 4>& values) override {
        asked_motors = values;
        ++motor_requests;
        return motor_test.request(values, 0);
    }
    bool set_motor_direction(std::size_t motor, bool reversed) override {
        ++direction_requests;
        if (!direction_works) {
            return false;
        }
        asked_motor = motor;
        asked_reversed = reversed;
        return true;
    }
    bool start_accel_calibration() override {
        ++calibration_requests;
        if (!calibration_starts) {
            return false;
        }
        measurement = {.state = fc::AccelCalibrator::State::Measuring, .offset_g = {}};
        return true;
    }
    [[nodiscard]] fw::AccelCalibration accel_calibration() const override {
        return measurement;
    }
    bool restart_into_loader() override {
        ++loader_requests;
        return has_loader;
    }
    std::optional<std::size_t> logs(std::size_t first, std::span<fw::LogFile> out) override {
        if (!card) {
            return std::nullopt;
        }
        for (std::size_t i = 0; i < out.size() && first + i < log_files.size(); ++i) {
            out[i] = log_files[first + i];
        }
        return log_files.size();
    }
    std::optional<std::size_t> read_log(std::uint32_t number, std::uint32_t offset,
                                        std::span<std::uint8_t> out) override {
        if (!card || number != 1) {
            return std::nullopt;
        }
        const std::size_t n =
            offset >= log_bytes.size() ? 0 : std::min(out.size(), log_bytes.size() - offset);
        std::copy_n(log_bytes.begin() + offset, n, out.begin());
        return n;
    }

    bool card{true};
    std::vector<fw::LogFile> log_files;
    std::vector<std::uint8_t> log_bytes;

    bool disarmed{true};
    bool has_loader{true};
    bool save_starts{true};
    bool save_works{true};
    bool save_under_way{false};
    int save_steps_left{0}; // how many times save_state() says Busy first
    int save_requests{};
    fc::Config cfg{};
    fc::Config storing{};
    fc::Config stored{};
    fw::LiveData sample{};
    std::optional<fw::FaultReport> fault_report;
    fw::StartUp started;
    fw::MotorTest motor_test;
    std::array<float, 4> asked_motors{};
    int applied{};
    int saves{};
    bool direction_works{true};
    std::size_t asked_motor{99};
    bool asked_reversed{};
    int motor_requests{};
    int direction_requests{};
    int loader_requests{};
    bool calibration_starts{true};
    int calibration_requests{};
    fw::AccelCalibration measurement{};
};

// One pass of the loop with no byte from the port: the answer it gives, or nothing.
std::vector<std::uint8_t> poll(fw::SettingsLink& link) {
    std::array<std::uint8_t, proto::kMspMaxPacket> out{};
    const auto size = link.poll(out);
    return {out.begin(), out.begin() + static_cast<std::ptrdiff_t>(size)};
}

// Sends a packet's bytes, then goes round the loop once more, as the firmware does; returns the
// answer, or nothing.
std::vector<std::uint8_t> send(fw::SettingsLink& link, const std::vector<std::uint8_t>& request) {
    std::array<std::uint8_t, proto::kMspMaxPacket> out{};
    std::vector<std::uint8_t> answer;
    for (const auto byte : request) {
        const auto size = link.on_byte(byte, out);
        if (size > 0) {
            answer.assign(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(size));
        }
    }
    return answer.empty() ? poll(link) : answer;
}

struct Fixture {
    FakeHost host;
    fw::SettingsLink link{host, "0.1.0", "TBS-LUCID-H7", fc::Config{}};
};

} // namespace

TEST_CASE("There are 45 settings and setting 3 is the angle limit, as the examples have it") {
    CHECK(fw::setting_count() == 45);
    REQUIRE(fw::setting_info(3));
    CHECK(fw::setting_info(3)->name == "angle.max_tilt_deg");
}

TEST_CASE("HELLO's reply matches the example") {
    Fixture f;
    CHECK(send(f.link, test::packet("hello request")) == test::packet("hello reply"));
}

TEST_CASE("SETTING 3's reply matches the example") {
    Fixture f;
    CHECK(send(f.link, test::packet("setting request")) == test::packet("setting reply"));
}

TEST_CASE("SET keeps the value and applies it, and the settings are then unsaved") {
    Fixture f;
    CHECK_FALSE(f.link.unsaved());
    CHECK(send(f.link, test::packet("set request")) == test::packet("set reply"));
    CHECK(f.host.cfg.angle.max_tilt_deg == 60.0F);
    CHECK(f.link.unsaved());
}

TEST_CASE("SET is refused while armed, and changes nothing") {
    Fixture f;
    f.host.disarmed = false;
    CHECK(send(f.link, test::packet("set request")) == test::packet("set refusal"));
    CHECK(f.host.cfg.angle.max_tilt_deg == 55.0F);
    CHECK(f.host.applied == 0);
}

TEST_CASE("SET moves a value outside the limits to the nearest limit") {
    Fixture f;
    // Setting 3 to 200: kept as 80.
    std::array<std::uint8_t, 6> data{};
    proto::ByteWriter w{data};
    w.u16(3);
    w.f32(200.0F);
    std::array<std::uint8_t, proto::kMspMaxPacket> request{};
    const auto size = proto::msp_encode(proto::MspDirection::Request, fw::kMsgSet, data, request);
    const auto answer =
        send(f.link, {request.begin(), request.begin() + static_cast<std::ptrdiff_t>(size)});
    REQUIRE(answer.size() == 15);
    CHECK(answer[2] == '>');
    CHECK(f.host.cfg.angle.max_tilt_deg == 80.0F);
}

TEST_CASE("SETTING past the end is refused") {
    Fixture f;
    std::array<std::uint8_t, 2> data{45, 0};
    std::array<std::uint8_t, proto::kMspMaxPacket> request{};
    const auto size =
        proto::msp_encode(proto::MspDirection::Request, fw::kMsgSetting, data, request);
    const auto answer =
        send(f.link, {request.begin(), request.begin() + static_cast<std::ptrdiff_t>(size)});
    REQUIRE(answer.size() == 9);
    CHECK(answer[2] == '!');
}

TEST_CASE("SAVE stores the settings in use, and they are no longer unsaved") {
    Fixture f;
    (void)send(f.link, test::packet("set request"));
    CHECK(send(f.link, test::packet("save request")) == test::packet("save reply"));
    CHECK(f.host.saves == 1);
    CHECK(f.host.stored.angle.max_tilt_deg == 60.0F);
    CHECK_FALSE(f.link.unsaved());
}

TEST_CASE("SAVE is refused while armed, and asks for nothing to be stored") {
    Fixture f;
    (void)send(f.link, test::packet("set request"));
    f.host.disarmed = false;
    const auto answer = send(f.link, test::packet("save request"));
    REQUIRE(answer.size() == 9);
    CHECK(answer[2] == '!');
    CHECK(f.host.save_requests == 0);
    CHECK(f.host.saves == 0);
    CHECK(f.link.unsaved());
}

TEST_CASE("SAVE is refused if storing fails, and the settings stay unsaved") {
    Fixture f;
    (void)send(f.link, test::packet("set request"));
    f.host.save_works = false;
    const auto answer = send(f.link, test::packet("save request"));
    REQUIRE(answer.size() == 9);
    CHECK(answer[2] == '!');
    CHECK(f.link.unsaved());
}

TEST_CASE("SAVE is refused if storing can't start, and the settings stay unsaved") {
    Fixture f;
    (void)send(f.link, test::packet("set request"));
    f.host.save_starts = false;
    const auto answer = send(f.link, test::packet("save request"));
    REQUIRE(answer.size() == 9);
    CHECK(answer[2] == '!');
    CHECK(f.link.unsaved());
    CHECK_FALSE(f.link.saving());
}

TEST_CASE("After a save that failed, settings that were saved before are unsaved too") {
    // Nothing was changed, so the settings in use are the saved ones. Storing them again begins
    // by erasing the flash, and fails: what was there is gone, and a power cut now loses it all.
    Fixture f;
    REQUIRE_FALSE(f.link.unsaved());
    f.host.save_works = false;
    const auto refused = send(f.link, test::packet("save request"));
    REQUIRE(refused.size() == 9);
    CHECK(refused[2] == '!');
    CHECK(f.link.unsaved());
    // It stays so, whatever is asked meanwhile, until a save works.
    (void)send(f.link, test::packet("hello request"));
    CHECK(f.link.unsaved());
    f.host.save_works = true;
    CHECK(send(f.link, test::packet("save request")) == test::packet("save reply"));
    CHECK_FALSE(f.link.unsaved());
}

TEST_CASE("A save that couldn't start has erased nothing: what was saved still is") {
    Fixture f;
    REQUIRE_FALSE(f.link.unsaved());
    f.host.save_starts = false;
    const auto refused = send(f.link, test::packet("save request"));
    REQUIRE(refused.size() == 9);
    CHECK(refused[2] == '!');
    CHECK_FALSE(f.link.unsaved());
}

TEST_CASE("SAVE's answer waits for the save to end, however many passes that takes") {
    Fixture f;
    (void)send(f.link, test::packet("set request"));
    f.host.save_steps_left = 3;
    CHECK(send(f.link, test::packet("save request")).empty()); // the first pass: busy
    CHECK(f.link.saving());
    CHECK(f.link.unsaved()); // not stored yet
    CHECK(poll(f.link).empty());
    CHECK(poll(f.link).empty());
    CHECK(poll(f.link) == test::packet("save reply"));
    CHECK_FALSE(f.link.saving());
    CHECK_FALSE(f.link.unsaved());
    CHECK(f.host.saves == 1);
    CHECK(poll(f.link).empty()); // the answer is given once
}

TEST_CASE("While a save is under way, what reads is answered and what changes is refused") {
    Fixture f;
    f.host.save_steps_left = 100;
    CHECK(send(f.link, test::packet("save request")).empty());

    CHECK(send(f.link, test::packet("hello request")) == test::packet("hello reply"));
    CHECK(send(f.link, test::packet("setting request")) == test::packet("setting reply"));
    CHECK(send(f.link, test::packet("set request")) == test::packet("set refusal"));
    CHECK(send(f.link, test::packet("motors request")) == test::packet("motors refusal"));
    CHECK(send(f.link, test::packet("direction request")) == test::packet("direction refusal"));
    CHECK(send(f.link, test::packet("loader request")) == test::packet("loader refusal"));
    const auto reset = send(f.link, test::packet("reset request"));
    REQUIRE(reset.size() == 9);
    CHECK(reset[2] == '!');
    CHECK(f.host.loader_requests == 0);
    CHECK(f.host.motor_requests == 0);
}

TEST_CASE("A second SAVE while one is under way is refused, and starts nothing") {
    Fixture f;
    f.host.save_steps_left = 1; // busy for the pass SAVE came in
    CHECK(send(f.link, test::packet("save request")).empty());
    const auto second = send(f.link, test::packet("save request"));
    REQUIRE(second.size() == 9);
    CHECK(second[2] == '!');
    CHECK(f.host.save_requests == 1);
    // The first still ends, and is answered.
    CHECK(poll(f.link) == test::packet("save reply"));
    CHECK(f.host.saves == 1);
}

TEST_CASE("A save that ends badly is refused then, and a new one can be started") {
    Fixture f;
    (void)send(f.link, test::packet("set request"));
    f.host.save_steps_left = 1;
    f.host.save_works = false;
    CHECK(send(f.link, test::packet("save request")).empty());
    const auto answer = poll(f.link);
    REQUIRE(answer.size() == 9);
    CHECK(answer[2] == '!');
    CHECK(f.link.unsaved());

    f.host.save_works = true;
    CHECK(send(f.link, test::packet("save request")) == test::packet("save reply"));
    CHECK_FALSE(f.link.unsaved());
}

TEST_CASE("What is stored is what was in use when SAVE came") {
    Fixture f;
    (void)send(f.link, test::packet("set request")); // setting 3 to 60
    f.host.save_steps_left = 1;                      // busy for the pass SAVE came in
    CHECK(send(f.link, test::packet("save request")).empty());
    CHECK(send(f.link, test::packet("set request")) == test::packet("set refusal"));
    CHECK(poll(f.link) == test::packet("save reply"));
    CHECK(f.host.stored.angle.max_tilt_deg == 60.0F);
    CHECK_FALSE(f.link.unsaved());
}

TEST_CASE("With no save under way, a pass of the loop asks the host nothing and says nothing") {
    Fixture f;
    f.host.save_under_way = true; // a host that would answer, if asked
    CHECK(poll(f.link).empty());
    CHECK(f.host.save_under_way);
}

TEST_CASE("RESET puts every setting back at its default, in memory only") {
    Fixture f;
    f.host.cfg.rates.roll.kp = 0.02F;
    f.host.cfg.gyro_cutoff_hz = 100.0F;
    CHECK(send(f.link, test::packet("reset request")) == test::packet("reset reply"));
    CHECK(f.host.cfg.rates.roll.kp == fc::Config{}.rates.roll.kp);
    CHECK(f.host.cfg.gyro_cutoff_hz == fc::Config{}.gyro_cutoff_hz);
    CHECK(f.host.saves == 0);
}

TEST_CASE("RESET is refused while armed, and changes nothing") {
    Fixture f;
    f.host.cfg.rates.roll.kp = 0.02F;
    f.host.disarmed = false;
    const auto answer = send(f.link, test::packet("reset request"));
    REQUIRE(answer.size() == 9);
    CHECK(answer[2] == '!');
    CHECK(f.host.cfg.rates.roll.kp == 0.02F);
    CHECK(f.host.applied == 0);
    CHECK(f.link.unsaved()); // still: the changed gain is not what is stored
}

TEST_CASE("LIVE's reply matches the example, with the unsaved flag from the link") {
    Fixture f;
    auto& s = f.host.sample;
    s.time_ms = 12345;
    s.state = fc::ArmState::Disarmed;
    s.arm_block = fw::LiveArmBlock::NoLink;
    s.angle_mode = true;
    s.attitude_deg = {.x = 1.5F, .y = -2.0F, .z = 90.0F};
    s.gyro_dps = {.x = 12.3F, .y = -4.5F, .z = 0.7F};
    s.rate_target_dps = {.x = 10.0F, .y = -5.0F, .z = 0.0F};
    s.motors = {0.125F, 0.13F, 0.12F, 0.128F};
    s.battery_mv = 16800;
    s.slowest_step_us = 180;
    s.log = fw::LiveLog::Ready;
    s.channels_us = {1500, 1500, 1000, 1500};
    s.channel_count = 4;
    CHECK(send(f.link, test::packet("live request")) == test::packet("live reply"));
}

TEST_CASE("Replies and other directions get no answer") {
    Fixture f;
    CHECK(send(f.link, test::packet("hello reply")).empty());
    CHECK(f.link.requests() == 0);
}

TEST_CASE("An unknown message is refused") {
    Fixture f;
    std::array<std::uint8_t, proto::kMspMaxPacket> request{};
    const auto size = proto::msp_encode(proto::MspDirection::Request, 0x5099, {}, request);
    const auto answer =
        send(f.link, {request.begin(), request.begin() + static_cast<std::ptrdiff_t>(size)});
    REQUIRE(answer.size() == 9);
    CHECK(answer[2] == '!');
    CHECK(f.link.requests() == 1);
}

TEST_CASE("FAULT's reply says the last run ended without a fault, as the example") {
    Fixture f;
    CHECK(send(f.link, test::packet("fault request")) == test::packet("fault reply"));
}

TEST_CASE("FAULT's reply carries the fault handler's registers, as the examples") {
    Fixture f;
    f.host.fault_report = fw::FaultReport{.pc = 0x08001234U,
                                          .lr = 0x08000F57U,
                                          .xpsr = 0x01000000U,
                                          .cfsr = 0x00010000U,
                                          .hfsr = 0x40000000U};
    CHECK(send(f.link, test::packet("fault request")) ==
          test::packet("fault reply undefined instruction"));

    f.host.fault_report = fw::FaultReport{.pc = 0x08002468U,
                                          .lr = 0x080024ABU,
                                          .xpsr = 0x0100000FU,
                                          .cfsr = 0x00008200U,
                                          .hfsr = 0x40000000U,
                                          .mmfar = 0x60000000U,
                                          .bfar = 0x60000000U};
    CHECK(send(f.link, test::packet("fault request")) == test::packet("fault reply bus error"));
}

TEST_CASE("STARTUP's reply says every part started and the settings loaded, as the example") {
    Fixture f;
    f.host.started.saved_settings = fw::SettingsLoad::Loaded;
    f.host.started.restarted_by = fw::ResetCause::PowerOn;
    CHECK(send(f.link, test::packet("startup request")) == test::packet("startup reply"));
}

TEST_CASE("STARTUP's reply carries the parts that failed and the settings' fate, as the example") {
    Fixture f;
    f.host.started.note(fw::StartUpPart::Motors, false);
    f.host.started.note(fw::StartUpPart::Battery, false);
    f.host.started.saved_settings = fw::SettingsLoad::OtherList;
    f.host.started.restarted_by = fw::ResetCause::Watchdog;
    CHECK(send(f.link, test::packet("startup request")) == test::packet("startup reply failures"));
}

TEST_CASE("STARTUP's reply says the settings were partly loaded, as the example") {
    Fixture f;
    f.host.started.saved_settings = fw::SettingsLoad::Partly;
    f.host.started.restarted_by = fw::ResetCause::Software;
    CHECK(send(f.link, test::packet("startup request")) == test::packet("startup reply partly"));
}

TEST_CASE("STARTUP's reply says the clock isn't the board's and the settings were damaged, as "
          "the example") {
    Fixture f;
    f.host.started.note(fw::StartUpPart::Clock, false);
    f.host.started.saved_settings = fw::SettingsLoad::Damaged;
    f.host.started.restarted_by = fw::ResetCause::PowerOn;
    CHECK(send(f.link, test::packet("startup request")) == test::packet("startup reply clock"));
    // A save in this run lets it arm again, and leaves what the start found as it was.
    f.host.started.note_saved();
    CHECK(send(f.link, test::packet("startup request")) == test::packet("startup reply clock"));
}

TEST_CASE("STARTUP is answered while armed too: it changes nothing") {
    Fixture f;
    f.host.disarmed = false;
    f.host.started.saved_settings = fw::SettingsLoad::Loaded;
    f.host.started.restarted_by = fw::ResetCause::PowerOn;
    CHECK(send(f.link, test::packet("startup request")) == test::packet("startup reply"));
}

TEST_CASE("FAULT is answered while armed too: it changes nothing") {
    Fixture f;
    f.host.disarmed = false;
    CHECK(send(f.link, test::packet("fault request")) == test::packet("fault reply"));
}

TEST_CASE("MOTORS passes the values on and replies with those used, as the example") {
    Fixture f;
    CHECK(send(f.link, test::packet("motors request")) == test::packet("motors reply"));
    CHECK(f.host.asked_motors == std::array<float, 4>{0.05F, 0.0F, 0.0F, 0.2F});
    CHECK(send(f.link, test::packet("motors stop request")) == test::packet("motors stop reply"));
    CHECK(f.host.asked_motors == std::array<float, 4>{0.0F, 0.0F, 0.0F, 0.0F});
}

TEST_CASE("MOTORS is refused while armed, and asks nothing of the motors") {
    Fixture f;
    f.host.disarmed = false;
    CHECK(send(f.link, test::packet("motors request")) == test::packet("motors refusal"));
    CHECK(f.host.motor_requests == 0);
}

TEST_CASE("MOTORS with fewer than four motors' values is refused") {
    Fixture f;
    std::array<std::uint8_t, 6> data{50, 0, 0, 0, 0, 0};
    std::array<std::uint8_t, proto::kMspMaxPacket> request{};
    const auto size =
        proto::msp_encode(proto::MspDirection::Request, fw::kMsgMotors, data, request);
    const auto answer =
        send(f.link, {request.begin(), request.begin() + static_cast<std::ptrdiff_t>(size)});
    CHECK(answer == test::packet("motors refusal"));
    CHECK(f.host.motor_requests == 0);
}

TEST_CASE("DIRECTION passes the motor and the way on, and replies with both, as the examples") {
    Fixture f;
    CHECK(send(f.link, test::packet("direction request")) == test::packet("direction reply"));
    CHECK(f.host.asked_motor == 1);
    CHECK(f.host.asked_reversed);
    CHECK(send(f.link, test::packet("direction normal request")) ==
          test::packet("direction normal reply"));
    CHECK(f.host.asked_motor == 3);
    CHECK_FALSE(f.host.asked_reversed);
    CHECK(f.host.direction_requests == 2);
}

TEST_CASE("DIRECTION is refused while armed, and asks nothing of the motors") {
    Fixture f;
    f.host.disarmed = false;
    CHECK(send(f.link, test::packet("direction request")) == test::packet("direction refusal"));
    CHECK(f.host.direction_requests == 0);
}

TEST_CASE("DIRECTION is refused if the board can't send it, or one is still being sent") {
    Fixture f;
    f.host.direction_works = false;
    CHECK(send(f.link, test::packet("direction request")) == test::packet("direction refusal"));
    CHECK(f.host.direction_requests == 1);
}

TEST_CASE("DIRECTION for a fifth motor, a third way, or with a byte missing is refused") {
    const std::vector<std::vector<std::uint8_t>> bad{{4, 0}, {255, 1}, {0, 2}, {1, 255}, {1}, {}};
    for (const auto& data : bad) {
        CAPTURE(data);
        Fixture f;
        std::array<std::uint8_t, proto::kMspMaxPacket> request{};
        const auto size =
            proto::msp_encode(proto::MspDirection::Request, fw::kMsgDirection, data, request);
        const auto answer =
            send(f.link, {request.begin(), request.begin() + static_cast<std::ptrdiff_t>(size)});
        CHECK(answer == test::packet("direction refusal"));
        CHECK(f.host.direction_requests == 0);
    }
}

namespace {

using Measurement = fc::AccelCalibrator::State;

// Offsets the size of the ones the Lucid's accelerometer has.
constexpr fc::Vec3 kMeasured{.x = 0.028F, .y = -0.046F, .z = -0.012F};

// A quad with angle mode's trims set, as one that was levelled by them before.
void set_trims(Fixture& f) {
    f.host.cfg.angle.trim_roll_deg = 2.4F;
    f.host.cfg.angle.trim_pitch_deg = -1.4F;
}

} // namespace

TEST_CASE("CALIBRATE's answer waits for the measurement, however many passes that takes") {
    Fixture f;
    CHECK(send(f.link, test::packet("calibrate request")).empty());
    CHECK(f.host.calibration_requests == 1);
    CHECK(f.link.calibrating());
    int answers = 0;
    for (int pass = 0; pass < 50; ++pass) {
        answers += poll(f.link).empty() ? 0 : 1;
    }
    CHECK(answers == 0);
    CHECK(f.link.calibrating());
    CHECK(f.host.applied == 0);
}

TEST_CASE("A calibration that was made puts the offsets in use, with the trims at 0") {
    Fixture f;
    set_trims(f);
    CHECK(send(f.link, test::packet("calibrate request")).empty());
    f.host.measurement = {.state = Measurement::Done, .offset_g = kMeasured};
    CHECK(poll(f.link) == test::packet("calibrate reply measured"));
    CHECK_FALSE(f.link.calibrating());
    // The offsets are in use, and the trims they replace are 0, as Betaflight leaves its own.
    CHECK(f.host.applied == 1);
    CHECK(f.host.cfg.accel_offset_g.x == kMeasured.x);
    CHECK(f.host.cfg.accel_offset_g.y == kMeasured.y);
    CHECK(f.host.cfg.accel_offset_g.z == kMeasured.z);
    CHECK(f.host.cfg.angle.trim_roll_deg == 0.0F);
    CHECK(f.host.cfg.angle.trim_pitch_deg == 0.0F);
    // In memory only: SAVE is what keeps them.
    CHECK(f.link.unsaved());
    CHECK(f.host.save_requests == 0);
    // And it is said once.
    CHECK(poll(f.link).empty());
    CHECK(f.host.applied == 1);
}

TEST_CASE("CALIBRATE changes nothing but the offsets and the trims") {
    Fixture f;
    set_trims(f);
    f.host.cfg.angle.kp = 5.0F;
    f.host.cfg.rates.roll.kp = 0.002F;
    fc::Config want = f.host.cfg;
    want.accel_offset_g = kMeasured;
    want.angle.trim_roll_deg = 0.0F;
    want.angle.trim_pitch_deg = 0.0F;

    CHECK(send(f.link, test::packet("calibrate request")).empty());
    f.host.measurement = {.state = Measurement::Done, .offset_g = kMeasured};
    CHECK(poll(f.link) == test::packet("calibrate reply measured"));
    CHECK(fw::same_settings(f.host.cfg, want));
}

TEST_CASE("A calibration the quad moved in, or wasn't level for, says so and changes nothing") {
    Fixture f;
    set_trims(f);
    CHECK(send(f.link, test::packet("calibrate request")).empty());
    SECTION("moved") {
        f.host.measurement.state = Measurement::Moved;
        CHECK(poll(f.link) == test::packet("calibrate reply moved"));
    }
    SECTION("not level") {
        f.host.measurement.state = Measurement::NotLevel;
        CHECK(poll(f.link) == test::packet("calibrate reply not level"));
    }
    CHECK_FALSE(f.link.calibrating());
    CHECK(f.host.applied == 0);
    CHECK(f.host.cfg.angle.trim_roll_deg == 2.4F);
    CHECK(f.host.cfg.accel_offset_g.x == 0.0F);
    // Another can be started.
    CHECK(send(f.link, test::packet("calibrate request")).empty());
    CHECK(f.host.calibration_requests == 2);
}

TEST_CASE("A calibration that was abandoned is refused, and changes nothing") {
    Fixture f;
    CHECK(send(f.link, test::packet("calibrate request")).empty());
    f.host.measurement.state = Measurement::Idle;
    CHECK(poll(f.link) == test::packet("calibrate refusal"));
    CHECK_FALSE(f.link.calibrating());
    CHECK(f.host.applied == 0);
}

TEST_CASE("A calibration that ends with the quad armed is refused, and changes nothing") {
    Fixture f;
    CHECK(send(f.link, test::packet("calibrate request")).empty());
    f.host.disarmed = false;
    f.host.measurement = {.state = Measurement::Done, .offset_g = kMeasured};
    CHECK(poll(f.link) == test::packet("calibrate refusal"));
    CHECK(f.host.applied == 0);
    CHECK(f.host.cfg.accel_offset_g.x == 0.0F);
}

TEST_CASE("CALIBRATE is refused while armed, and asks for no measurement") {
    Fixture f;
    f.host.disarmed = false;
    CHECK(send(f.link, test::packet("calibrate request")) == test::packet("calibrate refusal"));
    CHECK(f.host.calibration_requests == 0);
    CHECK_FALSE(f.link.calibrating());
}

TEST_CASE("CALIBRATE is refused if the measurement can't start") {
    Fixture f;
    f.host.calibration_starts = false;
    CHECK(send(f.link, test::packet("calibrate request")) == test::packet("calibrate refusal"));
    CHECK(f.host.calibration_requests == 1);
    CHECK_FALSE(f.link.calibrating());
    CHECK(poll(f.link).empty());
}

TEST_CASE("While a calibration is under way, what reads is answered and what changes is refused") {
    Fixture f;
    CHECK(send(f.link, test::packet("calibrate request")).empty());

    CHECK(send(f.link, test::packet("hello request")) == test::packet("hello reply"));
    CHECK(send(f.link, test::packet("setting request")) == test::packet("setting reply"));
    CHECK(send(f.link, test::packet("set request")) == test::packet("set refusal"));
    CHECK(send(f.link, test::packet("motors request")) == test::packet("motors refusal"));
    CHECK(send(f.link, test::packet("direction request")) == test::packet("direction refusal"));
    CHECK(send(f.link, test::packet("loader request")) == test::packet("loader refusal"));
    CHECK(send(f.link, test::packet("calibrate request")) == test::packet("calibrate refusal"));
    const auto save = send(f.link, test::packet("save request"));
    REQUIRE(save.size() == 9);
    CHECK(save[2] == '!');
    CHECK(f.host.save_requests == 0);
    CHECK(f.host.calibration_requests == 1);
    CHECK(f.host.motor_requests == 0);

    // The first still ends, and is answered.
    f.host.measurement = {.state = Measurement::Done, .offset_g = kMeasured};
    CHECK(poll(f.link) == test::packet("calibrate reply measured"));
}

TEST_CASE("CALIBRATE is refused while a save is under way") {
    Fixture f;
    f.host.save_steps_left = 100;
    CHECK(send(f.link, test::packet("save request")).empty());
    CHECK(send(f.link, test::packet("calibrate request")) == test::packet("calibrate refusal"));
    CHECK(f.host.calibration_requests == 0);
}

TEST_CASE("What CALIBRATE measured is kept by a SAVE after it") {
    Fixture f;
    CHECK(send(f.link, test::packet("calibrate request")).empty());
    f.host.measurement = {.state = Measurement::Done, .offset_g = kMeasured};
    CHECK(poll(f.link) == test::packet("calibrate reply measured"));
    CHECK(send(f.link, test::packet("save request")) == test::packet("save reply"));
    CHECK(f.host.stored.accel_offset_g.y == kMeasured.y);
    CHECK_FALSE(f.link.unsaved());
}

TEST_CASE("LOADER asks for the restart once, and replies as the example") {
    Fixture f;
    CHECK(send(f.link, test::packet("loader request")) == test::packet("loader reply"));
    CHECK(f.host.loader_requests == 1);
}

TEST_CASE("LOADER is refused while armed, and asks for nothing") {
    Fixture f;
    f.host.disarmed = false;
    CHECK(send(f.link, test::packet("loader request")) == test::packet("loader refusal"));
    CHECK(f.host.loader_requests == 0);
}

TEST_CASE("LOADER is refused on a board with no loader") {
    Fixture f;
    f.host.has_loader = false;
    CHECK(send(f.link, test::packet("loader request")) == test::packet("loader refusal"));
}

namespace {

// A request for `message` with `data`, and the reply's data, or nothing if it was refused.
std::optional<std::vector<std::uint8_t>> ask(fw::SettingsLink& link, std::uint16_t message,
                                             const std::vector<std::uint8_t>& data) {
    std::array<std::uint8_t, proto::kMspMaxPacket> request{};
    const auto size = proto::msp_encode(proto::MspDirection::Request, message, data, request);
    const auto answer =
        send(link, {request.begin(), request.begin() + static_cast<std::ptrdiff_t>(size)});
    REQUIRE(answer.size() >= 9);
    if (answer[2] == '!') {
        return std::nullopt;
    }
    REQUIRE(answer[2] == '>');
    const std::size_t length = answer[6] | (static_cast<std::size_t>(answer[7]) << 8U);
    return std::vector<std::uint8_t>(answer.begin() + 8,
                                     answer.begin() + 8 + static_cast<std::ptrdiff_t>(length));
}

std::uint32_t le32(const std::vector<std::uint8_t>& b, std::size_t at) {
    std::uint32_t v = 0;
    for (std::size_t k = 4; k > 0; --k) {
        v = (v << 8U) | b[at + k - 1];
    }
    return v;
}

// A card with 14 logs, numbered 1 to 14, each its number of thousand bytes long.
void fourteen_logs(Fixture& f) {
    for (std::uint32_t n = 1; n <= 14; ++n) {
        f.host.log_files.push_back({.number = n, .first_cluster = 3, .size = n * 1000});
    }
}

} // namespace

TEST_CASE("LOGS lists the card's logs, twelve a reply") {
    Fixture f;
    fourteen_logs(f);
    const auto reply = ask(f.link, fw::kMsgLogs, {0, 0});
    REQUIRE(reply);
    REQUIRE(reply->size() == 3 + (12 * 8));
    CHECK((*reply)[0] == 14); // in all
    CHECK((*reply)[2] == 12); // here
    CHECK(le32(*reply, 3) == 1);
    CHECK(le32(*reply, 7) == 1000);
}

TEST_CASE("LOGS from the thirteenth gives the last two, and past the end none") {
    Fixture f;
    fourteen_logs(f);
    auto reply = ask(f.link, fw::kMsgLogs, {12, 0});
    REQUIRE(reply);
    CHECK((*reply)[2] == 2);
    CHECK(le32(*reply, 3 + 8) == 14);
    CHECK(le32(*reply, 3 + 8 + 4) == 14000);
    reply = ask(f.link, fw::kMsgLogs, {20, 0});
    REQUIRE(reply);
    CHECK((*reply)[2] == 0);
}

TEST_CASE("LOG_READ sends a log's bytes, at most 120 a reply, and none past its end") {
    Fixture f;
    for (int i = 0; i < 250; ++i) {
        f.host.log_bytes.push_back(static_cast<std::uint8_t>(i));
    }
    auto reply = ask(f.link, fw::kMsgLogRead, {1, 0, 0, 0, 200, 0, 0, 0});
    REQUIRE(reply);
    REQUIRE(reply->size() == 4 + 50);
    CHECK(le32(*reply, 0) == 200);
    CHECK((*reply)[4] == 200);
    reply = ask(f.link, fw::kMsgLogRead, {1, 0, 0, 0, 0, 0, 0, 0});
    REQUIRE(reply);
    CHECK(reply->size() == 4 + fw::kLogReadBytes);
    reply = ask(f.link, fw::kMsgLogRead, {1, 0, 0, 0, 250, 0, 0, 0});
    REQUIRE(reply);
    CHECK(reply->size() == 4);
}

TEST_CASE("LOGS and LOG_READ are refused with no card, or a log that isn't there") {
    Fixture f;
    CHECK_FALSE(ask(f.link, fw::kMsgLogRead, {2, 0, 0, 0, 0, 0, 0, 0}));
    CHECK_FALSE(ask(f.link, fw::kMsgLogRead, {1, 0, 0})); // cut short
    f.host.card = false;
    CHECK_FALSE(ask(f.link, fw::kMsgLogs, {0, 0}));
}
