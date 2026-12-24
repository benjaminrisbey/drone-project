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

// A step a millisecond after the last one made here: so each gets a frame, if a change is being
// sent. The tests of the pace itself give their own times.
auto next_ms(fw::MotorDirection& change, bool disarmed = true) {
    static std::uint32_t us = 1'000'000;
    us += 1000;
    return change.next(disarmed, us);
}

// Every frame's command until the change is over, a millisecond apart, checking each is for
// `motor`.
std::vector<std::uint16_t> run(fw::MotorDirection& change, std::size_t motor) {
    std::vector<std::uint16_t> commands;
    while (const auto out = next_ms(change)) {
        CHECK(out->motor == motor);
        CHECK(out->send);
        commands.push_back(out->command);
        REQUIRE(commands.size() < 10'000); // it must end
    }
    return commands;
}

// What a run of control steps sends until the change is over, the steps `step_us` apart from
// `from_us`: every frame's command, the most steps there were from one frame to the next, and
// how long it all took.
struct Paced {
    std::vector<std::uint16_t> commands;
    std::uint32_t took_us{};
    std::uint32_t most_steps_a_frame{};
    std::uint32_t fewest_steps_a_frame{~0U};
};
Paced run_paced(fw::MotorDirection& change, std::uint32_t step_us, std::uint32_t from_us) {
    Paced paced;
    std::uint32_t steps_since_frame = 0;
    for (std::uint32_t us = from_us;; us += step_us) {
        const auto out = change.next(true, us);
        if (!out) {
            paced.took_us = us - from_us;
            return paced;
        }
        ++steps_since_frame;
        if (out->send) {
            if (!paced.commands.empty()) {
                paced.most_steps_a_frame = std::max(paced.most_steps_a_frame, steps_since_frame);
                paced.fewest_steps_a_frame =
                    std::min(paced.fewest_steps_a_frame, steps_since_frame);
            }
            steps_since_frame = 0;
            paced.commands.push_back(out->command);
        } else {
            CHECK(out->command == proto::kDshotStop);
        }
        REQUIRE(us - from_us < 10'000'000U); // it must end
    }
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
    CHECK_FALSE(next_ms(change));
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
    CHECK_FALSE(next_ms(change));
}

TEST_CASE("Asking twice for the same change goes on with the first, from where it was") {
    fw::MotorDirection change;
    REQUIRE(change.start(1, true));
    const std::size_t before = 500;
    for (std::size_t i = 0; i < before; ++i) {
        CHECK(next_ms(change));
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
    CHECK(next_ms(change));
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
        CHECK(next_ms(change));
    }
    change.stop();
    CHECK_FALSE(change.busy());
    CHECK_FALSE(next_ms(change));
    REQUIRE(change.start(1, true));
    const auto commands = run(change, 1);
    CHECK(commands.front() == proto::kDshotStop);
    CHECK(count(commands, proto::kDshotSpinReversed) == fw::MotorDirection::kRepeats);
}

TEST_CASE("Arming ends a change, and it doesn't pick up again after disarming") {
    fw::MotorDirection change;
    REQUIRE(change.start(2, true));
    CHECK(next_ms(change));
    CHECK_FALSE(next_ms(change, /*disarmed=*/false));
    CHECK_FALSE(change.busy());
    CHECK_FALSE(next_ms(change));
}

TEST_CASE("With the IMU's 8000 steps a second, every eighth step sends a frame") {
    // As it was on the bench, where the ESC took the change.
    fw::MotorDirection change;
    REQUIRE(change.start(1, true));
    const Paced paced = run_paced(change, 125, 5'000'000);
    CHECK(paced.commands == whole_change(proto::kDshotSpinReversed));
    CHECK(paced.fewest_steps_a_frame == 8);
    CHECK(paced.most_steps_a_frame == 8);
    CHECK(paced.took_us > 2'119'000U);
    CHECK(paced.took_us < 2'121'000U);
}

TEST_CASE("With the tick's 1000 steps a second and no IMU, every step sends a frame") {
    // Paced by a count of eight steps, this took eight times as long: 17 s.
    fw::MotorDirection change;
    REQUIRE(change.start(1, true));
    const Paced paced = run_paced(change, 1000, 5'000'000);
    CHECK(paced.commands == whole_change(proto::kDshotSpinReversed));
    CHECK(paced.most_steps_a_frame == 1);
    CHECK(paced.took_us == 2'120'000U);
}

TEST_CASE("A change takes about the same 2.12 s at any rate of steps") {
    for (const std::uint32_t step_us : {31U, 62U, 125U, 250U, 500U, 1000U}) {
        CAPTURE(step_us);
        fw::MotorDirection change;
        REQUIRE(change.start(2, false));
        const Paced paced = run_paced(change, step_us, 0);
        CHECK(paced.commands == whole_change(proto::kDshotSpinNormal));
        // No frame sooner than kFrameGapUs after the last, and none later than a step past
        // that: 2120 frames in 1.99 to 2.19 s.
        CHECK(paced.took_us >= 2119U * fw::MotorDirection::kFrameGapUs);
        CHECK(paced.took_us <= 2120U * (fw::MotorDirection::kFrameGapUs + step_us));
    }
}

TEST_CASE("The IMU's clock a few percent off the chip's still gives a frame every eighth step") {
    // The IMU samples by its own oscillator. Its 125 us measure 119 to 131 on the chip's clock
    // if the two are 5 % apart, either way.
    for (const std::uint32_t step_us : {119U, 122U, 128U, 131U}) {
        CAPTURE(step_us);
        fw::MotorDirection change;
        REQUIRE(change.start(0, true));
        const Paced paced = run_paced(change, step_us, 0);
        CHECK(paced.commands == whole_change(proto::kDshotSpinReversed));
        CHECK(paced.fewest_steps_a_frame == 8);
        CHECK(paced.most_steps_a_frame == 8);
    }
}

TEST_CASE("The steps between two frames send nothing, and don't move the change on") {
    fw::MotorDirection change;
    REQUIRE(change.start(2, false));
    REQUIRE(change.next(true, 100'000).value().send);
    int between = 0;
    for (std::uint32_t us = 100'125; us < 100'000 + fw::MotorDirection::kFrameGapUs; us += 125) {
        const fw::MotorDirection::Output out = change.next(true, us).value();
        between += !out.send && out.motor == 2 ? 1 : 0;
    }
    CHECK(between == 7);
    CHECK(change.busy());
    // The rest, from a millisecond after the first: one frame fewer than a whole change.
    const Paced rest = run_paced(change, 125, 101'000);
    CHECK(rest.commands.size() == whole_change(proto::kDshotSpinNormal).size() - 1);
}

TEST_CASE("A change's first frame goes on its first step, whatever the time") {
    // Even at the very time the last change's last frame went.
    fw::MotorDirection change;
    REQUIRE(change.start(0, true));
    const Paced first = run_paced(change, 1000, 0);
    REQUIRE_FALSE(change.busy());
    const std::uint32_t last_frame_us = first.took_us - 1000U;
    REQUIRE(change.start(0, false));
    const auto out = change.next(true, last_frame_us);
    REQUIRE(out);
    CHECK(out->send);
}

TEST_CASE("A gap in the steps doesn't bring a burst of frames after it") {
    // The loop is held up for 50 ms, by a read of the card: one frame at the next step, not 50.
    fw::MotorDirection change;
    REQUIRE(change.start(3, true));
    REQUIRE(change.next(true, 10'000)->send);
    REQUIRE(change.next(true, 60'000)->send);
    CHECK_FALSE(change.next(true, 60'125)->send);
    CHECK_FALSE(change.next(true, 60'875)->send);
    CHECK(change.next(true, 61'000)->send);
}

TEST_CASE("Arming on a step between two frames ends the change too") {
    fw::MotorDirection change;
    REQUIRE(change.start(1, false));
    REQUIRE(change.next(true, 7000)->send);
    CHECK_FALSE(change.next(false, 7125));
    CHECK_FALSE(change.busy());
}

TEST_CASE("The count of microseconds running out and starting again from 0 loses no frame") {
    // It does every 71 minutes. Here, a second into the change, half a millisecond after a
    // frame: the steps after that frame are either side of the count's end.
    fw::MotorDirection change;
    REQUIRE(change.start(1, true));
    const Paced paced = run_paced(change, 125, 0xFFFF'FFFFU - 1'000'500U);
    CHECK(paced.commands == whole_change(proto::kDshotSpinReversed));
    CHECK(paced.fewest_steps_a_frame == 8);
    CHECK(paced.most_steps_a_frame == 8);
}
