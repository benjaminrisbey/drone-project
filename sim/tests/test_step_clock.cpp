#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <sim/step_clock.hpp>

using Catch::Matchers::WithinAbs;

// Expected values are worked out from the rules in step_clock.hpp and the aim of kStepHz steps a
// second at any frame rate, never copied from what the code returns.
//
// Frame times are given in steps of the clock (frame_of), so what a test expects doesn't depend
// on how long a step is. Floats are rarely exact: a frame time that is a whole number of steps
// on paper can land a hair either side of it, so the tests use frame times part-way between
// whole steps, except where the rule holds either way.

namespace {

// A frame that lasts `steps` steps of the clock.
constexpr float frame_of(float steps) {
    return steps * sim::kStepDt;
}

constexpr int kStepsASecond = sim::kStepHz;

// Plays `frames` frames of `frame_time` seconds through a new clock and returns how many
// steps it handed out.
int steps_over_frames(int frames, float frame_time) {
    sim::StepClock clock;
    for (int frame = 0; frame < frames; ++frame) {
        clock.advance(frame_time);
    }
    return clock.total_steps();
}

} // namespace

// ---------------------------------------------------------------------------
// The constants: a 125 us step (8 kHz), and at most a quarter of a second per frame
// ---------------------------------------------------------------------------

TEST_CASE("the step clock's step is 125 us so the loop runs at 8 kHz, as the firmware's does",
          "[step_clock]") {
    CHECK(sim::kStepHz == 8000);
    CHECK_THAT(sim::kStepDt, WithinAbs(0.000125, 1e-10));
}

TEST_CASE("the step clock caps a frame at a quarter of a second", "[step_clock]") {
    CHECK_THAT(sim::kMaxFrameTime, WithinAbs(0.25, 1e-9));
}

// ---------------------------------------------------------------------------
// A new clock: running, no steps, an empty accumulator
// ---------------------------------------------------------------------------

TEST_CASE("a new step clock is running and has handed out no steps", "[step_clock]") {
    const sim::StepClock clock;
    CHECK_FALSE(clock.paused());
    CHECK(clock.total_steps() == 0);
}

TEST_CASE("a new step clock starts with an empty accumulator", "[step_clock]") {
    sim::StepClock clock;
    CHECK(clock.advance(frame_of(0.9F)) == 0);
}

// ---------------------------------------------------------------------------
// advance() while running: whole steps out, the remainder kept, each frame capped
// ---------------------------------------------------------------------------

TEST_CASE("the step clock hands out the whole steps in a frame", "[step_clock]") {
    CHECK(sim::StepClock{}.advance(frame_of(16.7F)) == 16);
    CHECK(sim::StepClock{}.advance(frame_of(33.9F)) == 33);
    CHECK(sim::StepClock{}.advance(frame_of(7.4F)) == 7);
    CHECK(sim::StepClock{}.advance(frame_of(123.4F)) == 123);
}

TEST_CASE("the step clock rounds down and never to the nearest", "[step_clock]") {
    // Rounding to the nearest would run a step whose time hasn't fully passed yet.
    CHECK(sim::StepClock{}.advance(frame_of(16.9F)) == 16);
    CHECK(sim::StepClock{}.advance(frame_of(1.9F)) == 1);
}

TEST_CASE("the step clock carries the time left over to the next frame", "[step_clock]") {
    sim::StepClock clock;
    CHECK(clock.advance(frame_of(16.7F)) == 16); // 0.7 of a step left
    CHECK(clock.advance(frame_of(16.7F)) == 17); // 0.7 + 16.7 = 17.4: 0.4 left
    CHECK(clock.advance(frame_of(16.7F)) == 17); // 0.4 + 16.7 = 17.1: 0.1 left
    CHECK(clock.advance(frame_of(16.7F)) == 16); // 0.1 + 16.7 = 16.8: 0.8 left
}

TEST_CASE("the step clock runs nothing until a whole step has built up", "[step_clock]") {
    sim::StepClock clock;
    CHECK(clock.advance(frame_of(0.4F)) == 0);
    CHECK(clock.advance(frame_of(0.4F)) == 0); // 0.8 of a step
    CHECK(clock.advance(frame_of(0.4F)) == 1); // 1.2 steps
}

TEST_CASE("the step clock counts exactly one step's worth as one step", "[step_clock]") {
    // The same float as the step itself, so no rounding can get in the way.
    sim::StepClock clock;
    CHECK(clock.advance(sim::kStepDt) == 1);
    CHECK(clock.advance(0.0F) == 0);
}

TEST_CASE("the step clock counts one step just past one step's worth", "[step_clock]") {
    CHECK(sim::StepClock{}.advance(frame_of(1.05F)) == 1);
    CHECK(sim::StepClock{}.advance(frame_of(1.1F)) == 1);
}

TEST_CASE("the step clock adds nothing for a zero or negative frame time", "[step_clock]") {
    sim::StepClock clock;
    CHECK(clock.advance(frame_of(0.7F)) == 0);
    CHECK(clock.advance(0.0F) == 0);
    CHECK(clock.advance(-0.01F) == 0);
    CHECK(clock.advance(-1.0F) == 0);
    // The 0.7 of a step is still there: a negative frame time must not have taken any away.
    CHECK(clock.advance(frame_of(0.4F)) == 1);
}

TEST_CASE("the step clock caps a long frame at a quarter of a second of steps", "[step_clock]") {
    for (const float frame_time : {0.5F, 2.0F, 20.0F, 3600.0F}) {
        const int steps = sim::StepClock{}.advance(frame_time);
        CAPTURE(frame_time, steps);
        CHECK(steps >= (kStepsASecond / 4) - 1); // 0.25 s, give or take a step of float rounding
        CHECK(steps <= kStepsASecond / 4);
    }
}

TEST_CASE("the step clock is back to normal the frame after a slow one", "[step_clock]") {
    sim::StepClock clock;
    clock.advance(20.0F); // a breakpoint: without the cap, twenty seconds of steps
    // A 60 fps frame owes a sixtieth of a second's steps (133.3 of them) plus less than one
    // step left over.
    const int steps = clock.advance(1.0F / 60.0F);
    CHECK(steps >= kStepsASecond / 60);
    CHECK(steps <= (kStepsASecond / 60) + 1);
}

TEST_CASE("the step clock never hands out more time than it was given", "[step_clock]") {
    // Half a minute of frames of uneven lengths (0 to 28.6 ms). After every frame, the steps
    // handed out cover the time given, to within one step, and never exceed it. The margin
    // is a tenth of a step, for float rounding built up over thousands of frames.
    sim::StepClock clock;
    double given = 0.0;
    const double margin = static_cast<double>(sim::kStepDt) / 10.0;
    for (int i = 0; i < 2000; ++i) {
        const float frame_time = static_cast<float>((i * 7) % 23) * 0.0013F;
        clock.advance(frame_time);
        given += static_cast<double>(frame_time);
        const double handed_out = clock.total_steps() * static_cast<double>(sim::kStepDt);
        CAPTURE(i, given, clock.total_steps());
        CHECK(handed_out <= given + margin);
        CHECK(given - handed_out < static_cast<double>(sim::kStepDt) + margin);
    }
}

TEST_CASE("a second of frames runs a second of steps on the step clock at any frame rate",
          "[step_clock]") {
    for (const int fps : {30, 60, 144, 240, 1000}) {
        const int steps = steps_over_frames(fps, 1.0F / static_cast<float>(fps));
        CAPTURE(fps, steps);
        CHECK(steps >= kStepsASecond - 1);
        CHECK(steps <= kStepsASecond + 1);
    }
}

TEST_CASE("ten seconds at 144 fps run ten seconds of steps on the step clock so no time is lost",
          "[step_clock]") {
    // A frame is 55.6 steps. Throwing away the time left over would give 55 a frame: 79 200,
    // not 80 000.
    const int steps = steps_over_frames(1440, 1.0F / 144.0F);
    CHECK(steps >= (10 * kStepsASecond) - 1);
    CHECK(steps <= (10 * kStepsASecond) + 1);
}

TEST_CASE("frames of uneven length still run a second of steps a second on the step clock",
          "[step_clock]") {
    // Five frame times that add up to 70 ms, repeated 100 times: 7 seconds.
    sim::StepClock clock;
    for (int repeat = 0; repeat < 100; ++repeat) {
        for (const float frame_time : {0.0071F, 0.0163F, 0.0042F, 0.0335F, 0.0089F}) {
            clock.advance(frame_time);
        }
    }
    CHECK(clock.total_steps() >= (7 * kStepsASecond) - 1);
    CHECK(clock.total_steps() <= (7 * kStepsASecond) + 1);
}

// ---------------------------------------------------------------------------
// Pause: the clock stops, and carries on with the time it had left over
// ---------------------------------------------------------------------------

TEST_CASE("toggle pause pauses a running step clock and resumes a paused one", "[step_clock]") {
    sim::StepClock clock;
    clock.toggle_pause();
    CHECK(clock.paused());
    clock.toggle_pause();
    CHECK_FALSE(clock.paused());
}

TEST_CASE("a paused step clock runs no steps however long the frames", "[step_clock]") {
    sim::StepClock clock;
    clock.toggle_pause();
    for (const float frame_time : {frame_of(16.7F), 0.5F, 20.0F}) {
        CAPTURE(frame_time);
        CHECK(clock.advance(frame_time) == 0);
    }
    CHECK(clock.total_steps() == 0);
}

TEST_CASE("a paused step clock keeps its accumulator as it was", "[step_clock]") {
    sim::StepClock clock;
    CHECK(clock.advance(frame_of(16.7F)) == 16); // 0.7 of a step left
    clock.toggle_pause();
    clock.advance(5.0F);
    clock.advance(5.0F);
    clock.toggle_pause();
    // Banking the paused time would give a quarter of a second of steps here.
    CHECK(clock.advance(frame_of(16.7F)) == 17); // 0.7 + 16.7 = 17.4
}

// ---------------------------------------------------------------------------
// reset(): an empty accumulator, a zero count, paused or running unchanged
// ---------------------------------------------------------------------------

TEST_CASE("step clock reset zeroes the step count", "[step_clock]") {
    sim::StepClock clock;
    clock.advance(frame_of(16.7F));
    clock.reset();
    CHECK(clock.total_steps() == 0);
}

TEST_CASE("step clock reset empties the accumulator", "[step_clock]") {
    sim::StepClock clock;
    CHECK(clock.advance(frame_of(16.9F)) == 16); // 0.9 of a step left
    clock.reset();
    CHECK(clock.advance(frame_of(0.2F)) == 0); // with the 0.9 still there, this would be 1
}

TEST_CASE("step clock reset leaves a paused clock paused and a running clock running",
          "[step_clock]") {
    sim::StepClock running;
    running.reset();
    CHECK_FALSE(running.paused());

    sim::StepClock paused;
    paused.toggle_pause();
    paused.reset();
    CHECK(paused.paused());
}

TEST_CASE("a reset step clock runs a second of steps a second like a new one", "[step_clock]") {
    sim::StepClock clock;
    clock.advance(frame_of(16.9F));
    clock.toggle_pause();
    clock.advance(frame_of(16.9F));
    clock.toggle_pause();
    clock.reset();
    for (int frame = 0; frame < 144; ++frame) {
        clock.advance(1.0F / 144.0F);
    }
    CHECK(clock.total_steps() >= kStepsASecond - 1);
    CHECK(clock.total_steps() <= kStepsASecond + 1);
}

TEST_CASE("the step clock's total is the sum of the steps it handed out", "[step_clock]") {
    sim::StepClock clock;
    int sum = 0;
    for (int i = 0; i < 300; ++i) {
        if (i == 100 || i == 200) {
            clock.toggle_pause(); // paused from frame 100 to 199
        }
        sum += clock.advance(static_cast<float>(i % 11) * 0.003F);
    }
    CHECK(clock.total_steps() == sum);
}
