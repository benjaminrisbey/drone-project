#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/rate_controller.hpp>
#include <fc/stick_shaper.hpp>
#include <fc/types.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

// The sticks' smoothing and feedforward on their own. The expected values are worked out from
// Betaflight's rules for them (fc/rc.c at 2026.6.2, with its defaults for a CRSF receiver), which
// stick_shaper.hpp gives, never copied from what the code returns.

namespace {

constexpr float kDt = 0.000125F; // the loop: 8 kHz
constexpr int kStepsASecond = 8000;

// Rates that are a straight line, 1000 dps at full stick, so that a stick's speed is the
// setpoint's in proportion.
fc::RateConfig straight_rates() {
    fc::RateConfig rates;
    rates.max_rate_dps = {.x = 1000.0F, .y = 1000.0F, .z = 1000.0F};
    rates.center_dps = rates.max_rate_dps;
    return rates;
}

fc::RcInput sticks(float roll = 0.0F, float throttle = 0.0F) {
    fc::RcInput rc;
    rc.roll = roll;
    rc.throttle = throttle;
    rc.link_ok = true;
    return rc;
}

// A radio sending a frame every `steps_a_frame` steps of the loop, feeding a shaper.
struct Radio {
    explicit Radio(int steps_a_frame_in, fc::RateConfig rates_in = straight_rates())
        : steps_a_frame(steps_a_frame_in), rates(rates_in), shaper(fc::StickConfig{}, kDt) {}

    // One step of the loop with the sticks where they are now: sent only if a frame is due.
    fc::ShapedSticks step(const fc::RcInput& now) {
        if (steps % steps_a_frame == 0) {
            sent = now;
            sent.frame = ++frames;
        }
        ++steps;
        return shaper.update(sent, rates, kDt);
    }
    fc::ShapedSticks run(const fc::RcInput& now, float seconds) {
        fc::ShapedSticks out;
        const int n = static_cast<int>(std::lround(seconds / kDt));
        for (int i = 0; i < n; ++i) {
            out = step(now);
        }
        return out;
    }

    int steps_a_frame;
    fc::RateConfig rates;
    fc::StickShaper shaper;
    fc::RcInput sent{};
    std::uint32_t frames{};
    int steps{};
};

} // namespace

// ---------------------------------------------------------------------------
// The cut-off
// ---------------------------------------------------------------------------

TEST_CASE("stick shaper: the cut-off is 0.375 of the radio's frames a second at factor 30",
          "[stick shaper]") {
    // Betaflight's 1.5 / (1 + factor / 10).
    CHECK_THAT(fc::stick_cutoff_hz(150.0F, 30.0F), WithinAbs(56.25, 1e-3));
    CHECK_THAT(fc::stick_cutoff_hz(250.0F, 30.0F), WithinAbs(93.75, 1e-3));
    CHECK_THAT(fc::stick_cutoff_hz(500.0F, 30.0F), WithinAbs(187.5, 1e-3));
    // A bigger factor smooths more.
    CHECK_THAT(fc::stick_cutoff_hz(150.0F, 50.0F), WithinAbs(37.5, 1e-3));
}

TEST_CASE("stick shaper: the cut-off never goes under 15 Hz", "[stick shaper]") {
    CHECK(fc::stick_cutoff_hz(20.0F, 30.0F) == fc::kStickCutoffMinHz); // 7.5 worked out
    CHECK(fc::stick_cutoff_hz(0.0F, 30.0F) == fc::kStickCutoffMinHz);
    CHECK(fc::stick_cutoff_hz(std::numeric_limits<float>::quiet_NaN(), 30.0F) ==
          fc::kStickCutoffMinHz);
}

TEST_CASE("stick shaper: a factor of 0, below 0 or not a number is the lightest smoothing",
          "[stick shaper]") {
    for (const float factor : {0.0F, -5.0F, std::numeric_limits<float>::quiet_NaN()}) {
        CHECK_THAT(fc::stick_cutoff_hz(100.0F, factor), WithinAbs(150.0, 1e-3));
    }
}

// ---------------------------------------------------------------------------
// The readings
// ---------------------------------------------------------------------------

TEST_CASE("stick shaper: the first step starts at the sticks as they are, with nothing moving",
          "[stick shaper]") {
    fc::StickShaper shaper(fc::StickConfig{}, kDt);
    const fc::RateConfig rates; // Betaflight's: half stick asks for 185 dps
    fc::RcInput rc = sticks(0.5F, 0.3F);
    rc.pitch = 1.0F; // forward: nose down at 670
    const fc::ShapedSticks out = shaper.update(rc, rates, kDt);
    CHECK_THAT(out.rate_dps.x, WithinAbs(185.0, 1e-3));
    CHECK_THAT(out.rate_dps.y, WithinAbs(-670.0, 1e-3));
    CHECK(out.rate_dps.z == 0.0F);
    CHECK_THAT(out.throttle, WithinAbs(0.3, 1e-6));
    CHECK(out.rate_change_dps_per_s.x == 0.0F);
    CHECK(out.rate_change_dps_per_s.y == 0.0F);
    CHECK(out.rate_change_dps_per_s.z == 0.0F);
}

TEST_CASE("stick shaper: a caller that never counts its readings is read 100 times a second",
          "[stick shaper]") {
    fc::StickShaper shaper(fc::StickConfig{}, kDt);
    const fc::RateConfig rates = straight_rates();
    shaper.update(sticks(), rates, kDt);
    // The stick moves straight after the first reading. Nothing comes of it until the next,
    // 10 ms (80 steps) after the first.
    const fc::RcInput moved = sticks(0.4F);
    for (int i = 0; i < 78; ++i) {
        REQUIRE(shaper.update(moved, rates, kDt).rate_dps.x == 0.0F);
    }
    bool started = false;
    for (int i = 0; i < 4 && !started; ++i) {
        started = shaper.update(moved, rates, kDt).rate_dps.x > 0.0F;
    }
    CHECK(started);
    // And it gets there.
    fc::ShapedSticks out;
    for (int i = 0; i < kStepsASecond / 5; ++i) {
        out = shaper.update(moved, rates, kDt);
    }
    CHECK_THAT(out.rate_dps.x, WithinAbs(400.0, 0.01));
    CHECK(shaper.frames_hz() == fc::kStickFramesAssumedHz);
    CHECK_THAT(shaper.cutoff_hz(), WithinAbs(37.5, 1e-3));
}

TEST_CASE("stick shaper: a counted reading is taken in on the step it comes", "[stick shaper]") {
    Radio radio(53);
    radio.run(sticks(), 0.5F);
    // The next frame carries a stick that has moved: the output moves on that very step, and
    // not on the steps before it.
    const fc::RcInput moved = sticks(0.4F);
    int steps_until_it_moves = 0;
    while (radio.step(moved).rate_dps.x == 0.0F && steps_until_it_moves < 1000) {
        ++steps_until_it_moves;
    }
    CHECK(steps_until_it_moves < 53);
    CHECK(radio.steps % 53 == 1); // the step that sent a frame
}

// ---------------------------------------------------------------------------
// How often the radio sends
// ---------------------------------------------------------------------------

TEST_CASE("stick shaper: it measures how often the radio's frames come", "[stick shaper]") {
    // A frame every 53 steps of 125 us: 150.9 a second. Every 32: 250. Every 16: 500.
    for (const int steps_a_frame : {53, 32, 16}) {
        Radio radio(steps_a_frame);
        radio.run(sticks(), 1.0F);
        const double sent_hz = static_cast<double>(kStepsASecond) / steps_a_frame;
        CAPTURE(steps_a_frame);
        CHECK_THAT(radio.shaper.frames_hz(), WithinRel(sent_hz, 0.01));
        CHECK_THAT(radio.shaper.cutoff_hz(), WithinRel(0.375 * sent_hz, 0.02));
    }
}

TEST_CASE("stick shaper: a radio that changes its rate is followed within a tenth of a second",
          "[stick shaper]") {
    Radio radio(53);
    radio.run(sticks(), 1.0F);
    REQUIRE_THAT(radio.shaper.frames_hz(), WithinRel(150.9, 0.01));
    // Three gaps in a row far off the same way, and the measure jumps there.
    radio.steps_a_frame = 16;
    radio.run(sticks(), 0.1F);
    CHECK_THAT(radio.shaper.frames_hz(), WithinRel(500.0, 0.02));
    CHECK_THAT(radio.shaper.cutoff_hz(), WithinRel(187.5, 0.03));
}

TEST_CASE("stick shaper: one late frame doesn't move the measure", "[stick shaper]") {
    Radio radio(53);
    radio.run(sticks(), 1.0F);
    const float before = radio.shaper.frames_hz();
    // A frame lost: one gap of twice the length, then back to normal.
    radio.steps_a_frame = 106;
    radio.steps = 0;
    for (int i = 0; i < 107; ++i) {
        radio.step(sticks());
    }
    radio.steps_a_frame = 53;
    radio.steps = 1;
    radio.run(sticks(), 0.02F);
    CHECK_THAT(radio.shaper.frames_hz(), WithinRel(static_cast<double>(before), 0.005));
}

TEST_CASE("stick shaper: gaps outside 0.95 to 65.5 ms, or with the link down, aren't measured",
          "[stick shaper]") {
    SECTION("ten frames a second") {
        Radio radio(800);
        radio.run(sticks(), 2.0F);
        CHECK(radio.shaper.frames_hz() == fc::kStickFramesAssumedHz);
    }
    SECTION("a frame every step") {
        Radio radio(1);
        radio.run(sticks(), 0.5F);
        CHECK(radio.shaper.frames_hz() == fc::kStickFramesAssumedHz);
    }
    SECTION("the link down") {
        Radio radio(53);
        fc::RcInput rc = sticks();
        rc.link_ok = false;
        radio.run(rc, 1.0F);
        CHECK(radio.shaper.frames_hz() == fc::kStickFramesAssumedHz);
    }
}

// ---------------------------------------------------------------------------
// The smoothing
// ---------------------------------------------------------------------------

namespace {

// How roll's rate and the throttle come up after a frame carries the sticks `moved` (roll asking
// for 500 dps, the throttle at 0.6), over 50 ms.
struct Rise {
    int half_way_rate{-1};     // steps from the frame to half way
    int half_way_throttle{-1}; // the same for the throttle
    bool went_back{};          // the rate ever came down
    bool went_past{};          // or went past where it was going
    float end_dps{};
};

Rise rise_of(Radio& radio, const fc::RcInput& moved) {
    while (radio.steps % radio.steps_a_frame != 0) { // up to the step a frame goes out on
        radio.step(sticks());
    }
    Rise rise;
    for (int step = 1; step <= 400; ++step) {
        const fc::ShapedSticks out = radio.step(moved);
        if (rise.half_way_rate < 0 && out.rate_dps.x >= 250.0F) {
            rise.half_way_rate = step;
        }
        if (rise.half_way_throttle < 0 && out.throttle >= 0.3F) {
            rise.half_way_throttle = step;
        }
        rise.went_back = rise.went_back || out.rate_dps.x < rise.end_dps;
        rise.went_past = rise.went_past || out.rate_dps.x > 500.0F + 1e-3F;
        rise.end_dps = out.rate_dps.x;
    }
    return rise;
}

} // namespace

TEST_CASE("stick shaper: a stick's jump comes out as a smooth rise, half way in 2.67 time "
          "constants",
          "[stick shaper]") {
    // Three low-passes in a row, each with the time constant 1 / (2 pi 1.9615 f): at the 56.6 Hz
    // a 150.9 Hz radio gets, 1.43 ms. The three together are half way up a step after 2.674 of
    // those (where 1 - e^-x (1 + x + x^2 / 2) is 0.5): 3.84 ms, 31 steps.
    Radio radio(53);
    radio.run(sticks(), 1.0F);
    const Rise rise = rise_of(radio, sticks(0.5F, 0.6F));
    CHECK_FALSE(rise.went_back);
    CHECK_FALSE(rise.went_past);
    CHECK(rise.half_way_rate >= 29);
    CHECK(rise.half_way_rate <= 33);
    CHECK(rise.half_way_throttle == rise.half_way_rate); // the throttle through the same filter
    CHECK_THAT(rise.end_dps, WithinAbs(500.0, 0.01));
}

TEST_CASE("stick shaper: a new smoothing factor is taken in flight, and the output doesn't jump",
          "[stick shaper]") {
    Radio radio(53);
    radio.run(sticks(0.5F), 1.0F);
    const float before = radio.shaper.cutoff_hz();
    radio.shaper.set_config({.smoothing_factor = 80.0F});
    CHECK_THAT(radio.shaper.cutoff_hz(), WithinRel(static_cast<double>(before) * 4.0 / 9.0, 1e-3));
    CHECK_THAT(radio.step(sticks(0.5F)).rate_dps.x, WithinAbs(500.0, 0.01));
}

TEST_CASE("stick shaper: a stick that isn't a number is left out, and the sticks before it stay",
          "[stick shaper]") {
    Radio radio(53);
    radio.run(sticks(0.5F, 0.4F), 1.0F);
    const fc::RcInput bad = sticks(std::numeric_limits<float>::quiet_NaN(), 0.4F);
    const fc::ShapedSticks out = radio.run(bad, 0.2F);
    CHECK_THAT(out.rate_dps.x, WithinAbs(500.0, 0.01));
    CHECK_THAT(out.throttle, WithinAbs(0.4, 1e-5));
    // A good one after it is taken as usual.
    CHECK_THAT(radio.run(sticks(0.2F, 0.4F), 0.3F).rate_dps.x, WithinAbs(200.0, 0.01));
}

// ---------------------------------------------------------------------------
// Feedforward
// ---------------------------------------------------------------------------

namespace {

// The stick `t` seconds into a move at `per_s` a second from the centre to `to`.
float moving(float t, float per_s, float to) {
    return std::min(t * per_s, to);
}

} // namespace

TEST_CASE("stick shaper: feedforward for a steadily moving stick is the speed of what it asks "
          "for",
          "[stick shaper]") {
    // Roll moved at 3 a second: 3000 dps a second with these rates. 10 of Betaflight's stick
    // units a frame, past the 7 under which it starts to count a move as jitter.
    Radio radio(53);
    radio.run(sticks(), 1.0F);
    fc::ShapedSticks out;
    for (int i = 0; i < 1600; ++i) { // 0.2 s: the stick is at 0.6
        out = radio.step(sticks(moving(static_cast<float>(i) * kDt, 3.0F, 1.0F)));
    }
    CHECK_THAT(out.rate_change_dps_per_s.x, WithinRel(3000.0, 0.03));
    CHECK(out.rate_change_dps_per_s.y == 0.0F);
}

TEST_CASE("stick shaper: feedforward dies away once the stick stops", "[stick shaper]") {
    Radio radio(53);
    radio.run(sticks(), 1.0F);
    fc::ShapedSticks out;
    for (int i = 0; i < 1600; ++i) {
        out = radio.step(sticks(moving(static_cast<float>(i) * kDt, 3.0F, 0.6F)));
    }
    REQUIRE(out.rate_change_dps_per_s.x > 2500.0F);
    out = radio.run(sticks(0.6F), 0.2F);
    CHECK(std::fabs(out.rate_change_dps_per_s.x) < 5.0F);
}

TEST_CASE("stick shaper: feedforward dies away when the radio's frames stop mid-move",
          "[stick shaper]") {
    // Left as it was, the last push would be held for as long as the link was down. With no
    // frame counted for 65.5 ms the sticks are read anyway, and a stick that hasn't moved
    // since has no speed.
    Radio radio(53);
    radio.run(sticks(), 1.0F);
    fc::ShapedSticks out;
    for (int i = 0; i < 1600; ++i) {
        out = radio.step(sticks(moving(static_cast<float>(i) * kDt, 3.0F, 1.0F)));
    }
    REQUIRE(out.rate_change_dps_per_s.x > 2500.0F);
    const fc::RcInput last_sent = radio.sent;
    for (int i = 0; i < kStepsASecond / 2; ++i) {
        out = radio.shaper.update(last_sent, radio.rates, kDt); // no new frame
    }
    CHECK(std::fabs(out.rate_change_dps_per_s.x) < 30.0F);
    CHECK_THAT(out.rate_dps.x, WithinAbs(static_cast<double>(last_sent.roll) * 1000.0, 0.1));
}

TEST_CASE("stick shaper: a trembling stick gets an eighth of its feedforward, a moving one all",
          "[stick shaper]") {
    // Betaflight's jitter factor, 7: a stick whose last two moves average under 7 of its units
    // (0.014 of the throw) has its feedforward scaled by (average + 1) / 8. A stick ticking
    // one unit up and one down each frame averages 1: a quarter. The same sizes of move ten
    // times bigger are past the 7, and whole.
    const auto biggest = [](float tick) {
        Radio radio(53);
        radio.run(sticks(), 1.0F);
        float most = 0.0F;
        for (int i = 0; i < 4000; ++i) {
            const bool up = (radio.steps / 53) % 2 == 0;
            most = std::max(
                most, std::fabs(radio.step(sticks(up ? tick : 0.0F)).rate_change_dps_per_s.x));
        }
        return most;
    };
    const float trembling = biggest(0.002F);   // 1 unit
    const float moving_stick = biggest(0.02F); // 10 units
    INFO("biggest feedforward: " << trembling << " trembling, " << moving_stick << " moving");
    // Ten times the move would be ten times the feedforward: the trembling one is a quarter of
    // that tenth.
    CHECK_THAT(trembling, WithinRel(0.25 * 0.1 * static_cast<double>(moving_stick), 0.1));
}

TEST_CASE("stick shaper: feedforward towards full stick is held back as the stick nears it, and "
          "away from it is not",
          "[stick shaper]") {
    // Roll at 6 a second, 6000 dps a second. Towards the stick's end the limit is 90 a second
    // times the room left before the full-stick rate: with 50 dps of room, 4500; at full stick,
    // nothing. So a stick arriving at full throw has its push coming down already (to 84 % as
    // it gets there, through the smoothing), where one stopping at 0.6 is pushed to the last.
    struct Push {
        float mid{};        // with the stick at 0.5, the start's boost over
        float on_arrival{}; // as the stick gets to where it is going
    };
    const auto towards = [](float to) {
        Radio radio(53);
        radio.run(sticks(), 1.0F);
        Push push;
        const int arrives = static_cast<int>(std::lround(to / 6.0F / kDt));
        for (int i = 0; i <= arrives; ++i) {
            const float t = static_cast<float>(i) * kDt;
            const float ff = radio.step(sticks(moving(t, 6.0F, to))).rate_change_dps_per_s.x;
            if (t <= 0.5F / 6.0F) {
                push.mid = ff;
            }
            push.on_arrival = ff;
        }
        return push;
    };
    const Push to_full = towards(1.0F);
    const Push part_way = towards(0.6F);
    INFO("to full stick: " << to_full.mid << " on the way, " << to_full.on_arrival
                           << " on arrival; to 0.6: " << part_way.mid << " and "
                           << part_way.on_arrival);
    CHECK_THAT(to_full.mid, WithinRel(6000.0, 0.05));
    CHECK(to_full.on_arrival < 0.9F * to_full.mid);
    CHECK(part_way.on_arrival > 0.95F * part_way.mid);

    // Back from full stick at the same speed: all of it, all the way.
    Radio radio(53);
    radio.run(sticks(1.0F), 1.0F);
    float away = 0.0F;
    for (int i = 0; i < 800; ++i) { // 0.1 s, back to 0.4
        away =
            radio.step(sticks(1.0F - (static_cast<float>(i) * kDt * 6.0F))).rate_change_dps_per_s.x;
    }
    CHECK_THAT(away, WithinRel(-6000.0, 0.05));
}

TEST_CASE("stick shaper: yaw's feedforward also holds a push while a turn is new",
          "[stick shaper]") {
    // Beside its speed, yaw gets 15 a second times how far the setpoint is from its own slow
    // average (100 ms). A yaw stick put over and held: the speed part is gone in a few frames,
    // and the hold part, which started at 15 x 300 = 4500, fades over a few tenths of a second.
    Radio radio(53);
    radio.run(sticks(), 1.0F);
    fc::RcInput rc = sticks();
    rc.yaw = 0.3F;
    const float at_60_ms = radio.run(rc, 0.06F).rate_change_dps_per_s.z;
    const float at_half_second = radio.run(rc, 0.44F).rate_change_dps_per_s.z;
    INFO("yaw feedforward: " << at_60_ms << " after 60 ms, " << at_half_second << " after 0.5 s");
    // After 60 ms: 9 frames, each taking 1/16 of what is left (a 6.6 ms gap against the 100 ms),
    // so 4500 x (15/16)^9 = 2520. The jitter rule scales only the speed part, which is all but
    // gone by now.
    CHECK_THAT(at_60_ms, WithinRel(4500.0 * std::pow(15.0 / 16.0, 9.0), 0.1));
    CHECK(at_half_second < 0.05F * at_60_ms);
    // Roll held over the same way has no hold: by then, a twentieth of yaw's is left of it.
    Radio other(53);
    other.run(sticks(), 1.0F);
    CHECK(std::fabs(other.run(sticks(0.3F), 0.06F).rate_change_dps_per_s.x) < 0.1F * at_60_ms);
}

// ---------------------------------------------------------------------------
// Starting again, as the flight controller does when it arms
// ---------------------------------------------------------------------------

TEST_CASE("stick shaper: restart starts the smoothing again at the sticks as they are",
          "[stick shaper]") {
    Radio radio(53);
    radio.run(sticks(0.5F, 1.0F), 1.0F);
    radio.shaper.restart();
    // Not eased down from the full throttle and the half roll it had: this step.
    const fc::ShapedSticks out = radio.shaper.update(sticks(-0.2F, 0.03F), radio.rates, kDt);
    CHECK_THAT(out.rate_dps.x, WithinAbs(-200.0, 1e-3));
    CHECK_THAT(out.throttle, WithinAbs(0.03, 1e-6));
    CHECK(out.rate_change_dps_per_s.x == 0.0F);
}

TEST_CASE("stick shaper: restart drops the feedforward of a stick that was moving",
          "[stick shaper]") {
    Radio radio(53);
    radio.run(sticks(), 1.0F);
    fc::ShapedSticks out;
    for (int i = 0; i < 1600; ++i) {
        out = radio.step(sticks(moving(static_cast<float>(i) * kDt, 3.0F, 1.0F)));
    }
    REQUIRE(out.rate_change_dps_per_s.x > 2500.0F);
    const fc::RcInput held = radio.sent; // the stick, where the radio last said it was
    radio.shaper.restart();
    // Gone at once, not eased away, and with the stick held there nothing brings it back.
    for (int i = 0; i < 800; ++i) {
        REQUIRE(radio.step(held).rate_change_dps_per_s.x == 0.0F);
    }
}

TEST_CASE("stick shaper: restart keeps the measure of how often the radio's frames come",
          "[stick shaper]") {
    Radio radio(32); // 250 a second
    radio.run(sticks(), 1.0F);
    const float frames_hz = radio.shaper.frames_hz();
    const float cutoff_hz = radio.shaper.cutoff_hz();
    REQUIRE_THAT(frames_hz, WithinRel(250.0, 0.01));
    radio.shaper.restart();
    CHECK(radio.shaper.frames_hz() == frames_hz);
    CHECK(radio.shaper.cutoff_hz() == cutoff_hz);
    radio.run(sticks(), 0.1F);
    CHECK_THAT(radio.shaper.frames_hz(), WithinRel(250.0, 0.01));
}

TEST_CASE("stick shaper: after a restart, until a reading is taken, the sticks are centred and "
          "the throttle is down",
          "[stick shaper]") {
    Radio radio(53);
    radio.run(sticks(0.5F, 1.0F), 1.0F);
    radio.shaper.restart();
    const fc::RcInput bad = sticks(std::numeric_limits<float>::quiet_NaN(), 1.0F);
    for (int i = 0; i < 400; ++i) {
        const fc::ShapedSticks out = radio.shaper.update(bad, radio.rates, kDt);
        REQUIRE(out.rate_dps.x == 0.0F);
        REQUIRE(out.throttle == 0.0F);
    }
    // The first good one is where the smoothing starts.
    CHECK_THAT(radio.shaper.update(sticks(0.2F, 0.4F), radio.rates, kDt).throttle,
               WithinAbs(0.4, 1e-6));
}
