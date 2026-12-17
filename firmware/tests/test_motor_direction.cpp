// Telling a motor's ESC which way to turn (firmware/core/motor_direction.hpp): the run of frames
// a change is made of, and everything that ends one.

#include <fw/motor_direction.hpp>
#include <proto/dshot.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace {

// Every step's command until the change is over, checking each is for `motor`.
std::vector<std::uint16_t> run(fw::MotorDirection& change, std::size_t motor) {
    std::vector<std::uint16_t> commands;
    while (const auto out = change.next(true)) {
        CHECK(out->motor == motor);
        commands.push_back(out->command);
        REQUIRE(commands.size() < 10'000); // it must end
    }
    return commands;
}

std::size_t count(const std::vector<std::uint16_t>& commands, std::uint16_t command) {
    return static_cast<std::size_t>(std::ranges::count(commands, command));
}

// A whole change, as it should be sent: stop, `direction` ten times, save ten times, stop.
std::vector<std::uint16_t> whole_change(std::uint16_t direction) {
    std::vector<std::uint16_t> commands(fw::MotorDirection::kSettleSteps, proto::kDshotStop);
    commands.insert(commands.end(), fw::MotorDirection::kRepeats, direction);
    commands.insert(commands.end(), fw::MotorDirection::kRepeats, proto::kDshotSaveSettings);
    commands.insert(commands.end(), fw::MotorDirection::kRestSteps, proto::kDshotStop);
    return commands;
}

// Whether a frame may carry this: "stop", a direction or "save". Never a throttle.
bool is_stop_or_command(std::uint16_t command) {
    return command == proto::kDshotStop || command == proto::kDshotSpinNormal ||
           command == proto::kDshotSpinReversed || command == proto::kDshotSaveSettings;
}

} // namespace

TEST_CASE("Nothing is sent until a change is asked for") {
    fw::MotorDirection change;
    CHECK_FALSE(change.busy());
    CHECK_FALSE(change.next(true));
}

TEST_CASE("A change is stop, the direction ten times, save ten times, then stop again") {
    fw::MotorDirection change;
    REQUIRE(change.start(1, true));
    CHECK(change.busy());
    const auto commands = run(change, 1);
    CHECK_FALSE(change.busy());
    CHECK(commands == whole_change(proto::kDshotSpinReversed));
    // 2 s of stop, 10 + 10 frames, 0.1 s of stop: what the wiki says a change takes.
    CHECK(commands.size() == 2120);
}

TEST_CASE("The normal way is its own command, and no frame carries the reversed one") {
    fw::MotorDirection change;
    REQUIRE(change.start(3, false));
    const auto commands = run(change, 3);
    CHECK(commands == whole_change(proto::kDshotSpinNormal));
    CHECK(count(commands, proto::kDshotSpinReversed) == 0);
}

TEST_CASE("Only stop, the two directions and save are ever sent: never a throttle") {
    for (const bool reversed : {false, true}) {
        for (std::size_t motor = 0; motor < fw::MotorDirection::kMotors; ++motor) {
            fw::MotorDirection change;
            REQUIRE(change.start(motor, reversed));
            const auto commands = run(change, motor);
            CHECK(std::ranges::all_of(commands, is_stop_or_command));
            CHECK(std::ranges::max(commands) <= proto::kDshotCommandMax);
        }
    }
}

TEST_CASE("A motor that doesn't exist is refused") {
    fw::MotorDirection change;
    CHECK_FALSE(change.start(4, true));
    CHECK_FALSE(change.start(255, false));
    CHECK_FALSE(change.busy());
    CHECK_FALSE(change.next(true));
}

TEST_CASE("Asking twice for the same change goes on with the first, from where it was") {
    fw::MotorDirection change;
    REQUIRE(change.start(1, true));
    const std::size_t before = 500;
    for (std::size_t i = 0; i < before; ++i) {
        CHECK(change.next(true));
    }
    CHECK(change.start(1, true));
    const auto rest = run(change, 1);
    const std::size_t whole = fw::MotorDirection::kSettleSteps +
                              (2 * fw::MotorDirection::kRepeats) + fw::MotorDirection::kRestSteps;
    CHECK(rest.size() == whole - before);
    CHECK(count(rest, proto::kDshotSpinReversed) == fw::MotorDirection::kRepeats);
    CHECK(count(rest, proto::kDshotSaveSettings) == fw::MotorDirection::kRepeats);
}

TEST_CASE("A different change is refused while the first is being sent, and taken after it") {
    fw::MotorDirection change;
    REQUIRE(change.start(0, true));
    CHECK(change.next(true));
    CHECK_FALSE(change.start(2, false));
    CHECK_FALSE(change.start(2, true));  // another motor
    CHECK_FALSE(change.start(0, false)); // the same motor, the other way
    // The first goes on as it was.
    const auto rest = run(change, 0);
    CHECK(count(rest, proto::kDshotSpinReversed) == fw::MotorDirection::kRepeats);
    CHECK(change.start(2, false));
    CHECK(count(run(change, 2), proto::kDshotSpinNormal) == fw::MotorDirection::kRepeats);
}

TEST_CASE("stop() ends a change at once, and the next one starts from the beginning") {
    fw::MotorDirection change;
    REQUIRE(change.start(1, true));
    for (std::uint32_t i = 0; i < fw::MotorDirection::kSettleSteps + 3; ++i) {
        CHECK(change.next(true));
    }
    change.stop();
    CHECK_FALSE(change.busy());
    CHECK_FALSE(change.next(true));
    REQUIRE(change.start(1, true));
    const auto commands = run(change, 1);
    CHECK(commands.front() == proto::kDshotStop);
    CHECK(count(commands, proto::kDshotSpinReversed) == fw::MotorDirection::kRepeats);
}

TEST_CASE("Arming ends a change, and it doesn't pick up again after disarming") {
    fw::MotorDirection change;
    REQUIRE(change.start(2, true));
    CHECK(change.next(true));
    CHECK_FALSE(change.next(false));
    CHECK_FALSE(change.busy());
    CHECK_FALSE(change.next(true));
}
