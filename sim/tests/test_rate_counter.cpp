#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <sim/rate_counter.hpp>
#include <sim/step_clock.hpp>

using Catch::Matchers::WithinAbs;

// Expected values come from the rule in rate_counter.hpp. Most tests use times that are exact in
// binary (0.125, 0.375, 0.5), so the arithmetic has nothing to round.

namespace {

// Calls add() `calls` times with the same numbers and returns the rate after the last.
float rate_after(sim::RateCounter& counter, int calls, int events, float seconds) {
    for (int call = 0; call < calls; ++call) {
        counter.add(events, seconds);
    }
    return counter.rate();
}

} // namespace

TEST_CASE("a new rate counter reads zero", "[rate_counter]") {
    const sim::RateCounter counter;
    CHECK(counter.rate() == 0.0F);
}

TEST_CASE("the rate counter reads zero until a whole second is counted", "[rate_counter]") {
    sim::RateCounter counter;
    CHECK(rate_after(counter, 7, 125, 0.125F) == 0.0F); // 0.875 s
    counter.add(124, 0.124F);                           // 0.999 s
    CHECK(counter.rate() == 0.0F);
}

TEST_CASE("the rate counter works out the rate once a second is counted", "[rate_counter]") {
    sim::RateCounter counter;
    CHECK_THAT(rate_after(counter, 8, 125, 0.125F), WithinAbs(1000.0, 1e-3));
}

TEST_CASE("the rate counter counts exactly one second as a whole second", "[rate_counter]") {
    sim::RateCounter counter;
    CHECK_THAT(rate_after(counter, 2, 500, 0.5F), WithinAbs(1000.0, 1e-3));

    sim::RateCounter in_one_go;
    in_one_go.add(60, 1.0F);
    CHECK_THAT(in_one_go.rate(), WithinAbs(60.0, 1e-3));
}

TEST_CASE("the rate counter divides by the time actually counted", "[rate_counter]") {
    sim::RateCounter counter;
    // 900 events in 1.125 s: 800 a second. Dividing by 1 would say 900.
    CHECK_THAT(rate_after(counter, 3, 300, 0.375F), WithinAbs(900.0 / 1.125, 1e-3));

    sim::RateCounter one_long_frame;
    one_long_frame.add(1500, 1.5F);
    CHECK_THAT(one_long_frame.rate(), WithinAbs(1000.0, 1e-3));
}

TEST_CASE("the rate counter keeps its rate until the next second is complete", "[rate_counter]") {
    sim::RateCounter counter;
    rate_after(counter, 8, 125, 0.125F);
    CHECK_THAT(rate_after(counter, 7, 0, 0.125F), WithinAbs(1000.0, 1e-3));
}

TEST_CASE("the rate counter starts both counts again after each second", "[rate_counter]") {
    sim::RateCounter counter;
    rate_after(counter, 3, 300, 0.375F); // 1.125 s counted, then both counts back to 0
    // 1000 events in exactly 1 s. Keeping the 0.125 s past the last second would give
    // 1000 / 1.125; keeping the events would give 1900.
    CHECK_THAT(rate_after(counter, 2, 500, 0.5F), WithinAbs(1000.0, 1e-3));
}

TEST_CASE("the rate counter reads zero for a second with no events", "[rate_counter]") {
    sim::RateCounter counter;
    rate_after(counter, 8, 125, 0.125F);
    CHECK(rate_after(counter, 8, 0, 0.125F) == 0.0F); // paused: the loop ran no steps
}

TEST_CASE("the rate counter shows a slow frame as a low rate", "[rate_counter]") {
    sim::RateCounter counter;
    counter.add(250, 2.0F); // a 2 s frame that could only run 250 steps
    CHECK_THAT(counter.rate(), WithinAbs(125.0, 1e-3));
}

TEST_CASE("the rate counter measures the step clock's 8000 steps a second at any frame rate",
          "[rate_counter]") {
    // Checked without a window: the clock and the counter fed as the windows feed them, each
    // frame's steps and its length, for three seconds at each frame rate.
    for (const int fps : {30, 60, 144}) {
        const float frame_time = 1.0F / static_cast<float>(fps);
        sim::StepClock clock;
        sim::RateCounter counter;
        for (int frame = 0; frame < 3 * fps; ++frame) {
            counter.add(clock.advance(frame_time), frame_time);
        }
        CAPTURE(fps, counter.rate());
        CHECK_THAT(counter.rate(), WithinAbs(static_cast<double>(sim::kStepHz), 16.0));
    }
}
