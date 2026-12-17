// The firmware's side of the settings link, against the example packets the settings page's
// tests use (firmware/tests/settings_link/packets.txt).

#include "packets.hpp"

#include <fw/fault_report.hpp>
#include <fw/live_data.hpp>
#include <fw/motor_test.hpp>
#include <fw/settings.hpp>
#include <fw/settings_link.hpp>

#include <catch2/catch_test_macros.hpp>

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
        if (!save_works) {
            return false;
        }
        stored = c;
        ++saves;
        return true;
    }
    [[nodiscard]] fw::LiveData live() const override {
        return sample;
    }
    [[nodiscard]] std::optional<fw::FaultReport> fault() const override {
        return fault_report;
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
    bool restart_into_loader() override {
        ++loader_requests;
        return has_loader;
    }

    bool disarmed{true};
    bool has_loader{true};
    bool save_works{true};
    fc::Config cfg{};
    fc::Config stored{};
    fw::LiveData sample{};
    std::optional<fw::FaultReport> fault_report;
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
};

// Sends a packet's bytes; returns the answer, or nothing.
std::vector<std::uint8_t> send(fw::SettingsLink& link, const std::vector<std::uint8_t>& request) {
    std::array<std::uint8_t, proto::kMspMaxPacket> out{};
    std::vector<std::uint8_t> answer;
    for (const auto byte : request) {
        const auto size = link.on_byte(byte, out);
        if (size > 0) {
            answer.assign(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(size));
        }
    }
    return answer;
}

struct Fixture {
    FakeHost host;
    fw::SettingsLink link{host, "0.1.0", "NUCLEO-F411RE", fc::Config{}};
};

} // namespace

TEST_CASE("There are 27 settings and setting 3 is the angle limit, as the examples have it") {
    CHECK(fw::setting_count() == 27);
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
    std::array<std::uint8_t, 2> data{27, 0};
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

TEST_CASE("SAVE is refused if storing fails, and the settings stay unsaved") {
    Fixture f;
    (void)send(f.link, test::packet("set request"));
    f.host.save_works = false;
    const auto answer = send(f.link, test::packet("save request"));
    REQUIRE(answer.size() == 9);
    CHECK(answer[2] == '!');
    CHECK(f.link.unsaved());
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
