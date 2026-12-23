#include <catch2/catch_test_macros.hpp>

#include <fc/runaway.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

// Runaway takeoff prevention: the rules in runaway.hpp, with Betaflight's numbers (fc/core.c).

namespace {

constexpr float kDt = 0.001F;

// A push on roll alone: its P term.
std::array<fc::PidTerms, 3> roll_push(float p) {
    std::array<fc::PidTerms, 3> pid{};
    pid[0].p = p;
    return pid;
}

constexpr fc::Vec3 kRolling{.x = 100.0F, .y = 0.0F, .z = 0.0F};
constexpr fc::Vec3 kCentred{};

// The most steps a disarm takes when the 75 ms run once, as for a quad that turns against the
// push: the step that starts the clock, then 76, since 75 of these steps can add up to just
// under 75 ms.
constexpr int kOnce = 77;
// And when they run twice, as for a quad that turns at one rate whatever the push, as one
// turned by hand does: it hasn't answered and hasn't gone the other way, so it is given the
// 75 ms once more. The clock starts again on the step that ends the time before, so each time
// more is at most 76 steps, and the least for one more is always past the most for one fewer.
constexpr int kTwice = kOnce + 76;
constexpr int kThreeTimes = kTwice + 76;
constexpr int kFourTimes = kThreeTimes + 76;

// Steps until update() asks for a disarm, up to `most`; `most` + 1 if it never does.
int steps_to_disarm(fc::RunawayGuard& guard, const std::array<fc::PidTerms, 3>& pid,
                    fc::Vec3 gyro_dps, int most = 1000) {
    for (int i = 1; i <= most; ++i) {
        if (guard.update(pid, gyro_dps, 0.3F, kCentred, kDt)) {
            return i;
        }
    }
    return most + 1;
}

// One axis's part in a flight made up for the guard: when it is pushed, how hard, and how its rate
// changes each step while it is.
struct AxisPlan {
    float push{};       // its P term while pushed: the sign is the way it is pushed
    int from{};         // pushed from this step...
    int until{};        // ...until this one
    float start_dps{};  // its rate at the first step
    float dps_a_step{}; // added to its rate each step it is pushed
};

// Steps until update() asks for a disarm, up to `most` (`most` + 1 if it never does), with the
// axes (roll, pitch, yaw) pushed and turning as planned.
int steps_to_disarm(fc::RunawayGuard& guard, const std::array<AxisPlan, 3>& plan, int most) {
    std::array<float, 3> rate{plan[0].start_dps, plan[1].start_dps, plan[2].start_dps};
    for (int i = 1; i <= most; ++i) {
        std::array<fc::PidTerms, 3> pid{};
        for (std::size_t a = 0; a < plan.size(); ++a) {
            if (i >= plan[a].from && i < plan[a].until) {
                pid[a].p = plan[a].push;
                rate[a] += plan[a].dps_a_step;
            }
        }
        if (guard.update(pid, {.x = rate[0], .y = rate[1], .z = rate[2]}, 0.3F, kCentred, kDt)) {
            return i;
        }
    }
    return most + 1;
}

// Yaw pushed at 0.9 for the whole flight, turning at 60 deg/s to begin with and gaining
// `dps_a_step` every step: 1 is 75 deg/s in the trigger's 75 ms.
constexpr AxisPlan yaw_answering(float dps_a_step) {
    return {.push = 0.9F, .from = 1, .until = 100000, .start_dps = 60.0F, .dps_a_step = dps_a_step};
}

// Yaw pushed the same way, turning at 200 deg/s to begin with and losing `dps_a_step` every
// step: going the other way from the push, and still turning fast enough to count for seconds.
constexpr AxisPlan yaw_against(float dps_a_step) {
    return {
        .push = 0.9F, .from = 1, .until = 100000, .start_dps = 200.0F, .dps_a_step = -dps_a_step};
}

// Steps until update() asks for a disarm, up to `most` (`most` + 1 if it never does), with yaw
// pushed at 0.9 throughout and turning at `yaw_dps_at(step)`.
template <typename RateAt>
int steps_to_disarm_on_yaw(fc::RunawayGuard& guard, RateAt&& yaw_dps_at, int most = 1000) {
    const std::array<fc::PidTerms, 3> pid{fc::PidTerms{}, fc::PidTerms{}, fc::PidTerms{.p = 0.9F}};
    for (int step = 1; step <= most; ++step) {
        const fc::Vec3 gyro_dps{.x = 0.0F, .y = 0.0F, .z = yaw_dps_at(step)};
        if (guard.update(pid, gyro_dps, 0.3F, kCentred, kDt)) {
            return step;
        }
    }
    return most + 1;
}

// Flies steadily (no push, the throttle at `throttle`, sticks as given) for `seconds`.
void fly_steadily(fc::RunawayGuard& guard, float seconds, float throttle,
                  fc::Vec3 sticks = kCentred) {
    const auto steps = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 0; i < steps; ++i) {
        REQUIRE_FALSE(guard.update({}, {}, throttle, sticks, kDt));
    }
}

} // namespace

TEST_CASE("runaway: a hard push while turning at one rate disarms after twice 75 ms of it",
          "[runaway]") {
    // Not answering, and not going the other way either: the 75 ms, and the one more it is
    // given to show which (runaway.hpp, against_dps).
    fc::RunawayGuard guard;
    REQUIRE(guard.watching());
    const int steps = steps_to_disarm(guard, roll_push(0.7F), kRolling);
    CHECK(steps > kOnce);
    CHECK(steps <= kTwice);
}

TEST_CASE("runaway: the push counted is P + I + D, before the output limit", "[runaway]") {
    // Betaflight's pidSum: limited only later, in the mixer.
    std::array<fc::PidTerms, 3> pid{};
    pid[1] = {.p = 0.3F, .i = 0.25F, .d = 0.1F, .output = 0.5F};
    fc::RunawayGuard guard;
    CHECK(steps_to_disarm(guard, pid, {.x = 0.0F, .y = -20.0F, .z = 0.0F}) <= kTwice);
    // Just under 0.6 in all: never.
    pid[1] = {.p = 0.3F, .i = 0.25F, .d = 0.04F, .output = 0.5F};
    fc::RunawayGuard under;
    CHECK(steps_to_disarm(under, pid, {.x = 0.0F, .y = -20.0F, .z = 0.0F}) == 1001);
}

TEST_CASE("runaway: not on the bench, pushing hard but turning slowly", "[runaway]") {
    // A quad held by hand, props off: its push can grow without limit, but it turns slowly.
    fc::RunawayGuard guard;
    CHECK(steps_to_disarm(guard, roll_push(1.0F), {.x = 15.0F, .y = -15.0F, .z = 50.0F}) == 1001);
    CHECK(guard.watching());
}

TEST_CASE("runaway: yaw needs 50 deg/s, roll and pitch 15", "[runaway]") {
    fc::RunawayGuard yaw;
    CHECK(steps_to_disarm(yaw, roll_push(0.7F), {.x = 0.0F, .y = 0.0F, .z = 51.0F}) <= kTwice);
    fc::RunawayGuard pitch;
    CHECK(steps_to_disarm(pitch, roll_push(0.7F), {.x = 0.0F, .y = 16.0F, .z = 0.0F}) <= kTwice);
}

TEST_CASE("runaway: a break in the push starts the clock again", "[runaway]") {
    fc::RunawayGuard guard;
    for (int i = 0; i < 70; ++i) {
        REQUIRE_FALSE(guard.update(roll_push(0.7F), kRolling, 0.3F, kCentred, kDt));
    }
    REQUIRE_FALSE(guard.update(roll_push(0.5F), kRolling, 0.3F, kCentred, kDt));
    CHECK(steps_to_disarm(guard, roll_push(0.7F), kRolling) > kOnce);
}

TEST_CASE("runaway: half a second of steady flying stands it down, for good", "[runaway]") {
    // Twice the 20 % throttle, with the sticks centred and no push to speak of.
    fc::RunawayGuard guard;
    fly_steadily(guard, 0.45F, 0.4F);
    CHECK(guard.watching());
    fly_steadily(guard, 0.06F, 0.4F);
    CHECK_FALSE(guard.watching());
    CHECK(steps_to_disarm(guard, roll_push(1.0F), kRolling) == 1001);
    guard.on_arm(); // the next flight, on the same battery
    CHECK_FALSE(guard.watching());
}

TEST_CASE("runaway: at 20 % throttle, steady flying needs a stick 15 % from the centre",
          "[runaway]") {
    fc::RunawayGuard centred;
    fly_steadily(centred, 1.0F, 0.25F);
    CHECK(centred.watching());
    fc::RunawayGuard yawing;
    fly_steadily(yawing, 0.51F, 0.25F, {.x = 0.0F, .y = 0.0F, .z = -0.2F});
    CHECK_FALSE(yawing.watching());
}

TEST_CASE("runaway: with a push past 0.1, flying doesn't count as steady", "[runaway]") {
    fc::RunawayGuard guard;
    for (int i = 0; i < 1000; ++i) {
        REQUIRE_FALSE(guard.update(roll_push(0.15F), {}, 0.5F, kCentred, kDt));
    }
    CHECK(guard.watching());
}

TEST_CASE("runaway: at 75 % throttle, a quarter of a second is enough", "[runaway]") {
    fc::RunawayGuard guard;
    fly_steadily(guard, 0.26F, 0.75F);
    CHECK_FALSE(guard.watching());
}

TEST_CASE("runaway: steady time adds up across breaks, until the next arming", "[runaway]") {
    fc::RunawayGuard guard;
    fly_steadily(guard, 0.3F, 0.4F);
    fly_steadily(guard, 1.0F, 0.1F); // too little throttle: a break
    fly_steadily(guard, 0.15F, 0.4F);
    CHECK(guard.watching());
    fly_steadily(guard, 0.06F, 0.4F);
    CHECK_FALSE(guard.watching());

    fc::RunawayGuard rearmed;
    fly_steadily(rearmed, 0.4F, 0.4F);
    rearmed.on_arm();
    fly_steadily(rearmed, 0.4F, 0.4F);
    CHECK(rearmed.watching());
}

TEST_CASE("runaway: switched off, it never disarms", "[runaway]") {
    fc::RunawayGuard guard({.enabled = false});
    CHECK_FALSE(guard.watching());
    CHECK(steps_to_disarm(guard, roll_push(1.0F), kRolling) == 1001);
}

// What the quad does about the push decides it (runaway.hpp, answer_dps and against_dps).

TEST_CASE("runaway: a quad turning the way it is pushed is let off, for as long as it does",
          "[runaway]") {
    // A full yaw flick: pushed past 0.6 for far longer than 75 ms, and gaining 75 deg/s in each.
    fc::RunawayGuard guard;
    CHECK(steps_to_disarm(guard, {AxisPlan{}, AxisPlan{}, yaw_answering(1.0F)}, 1000) == 1001);
    CHECK(guard.watching());
    // The other way round too: pushed to the left, and turning left faster and faster.
    fc::RunawayGuard left;
    const AxisPlan yaw_left{
        .push = -0.9F, .from = 1, .until = 100000, .start_dps = -60.0F, .dps_a_step = -1.0F};
    CHECK(steps_to_disarm(left, {AxisPlan{}, AxisPlan{}, yaw_left}, 1000) == 1001);
}

TEST_CASE("runaway: turning the other way from the push is a runaway, disarmed after 75 ms",
          "[runaway]") {
    // Pushed to the right, and turning left faster and faster: what a motor in the wrong place
    // does. Just as quick as the quad that answers, and disarmed as soon as ever.
    fc::RunawayGuard guard;
    const AxisPlan yaw{
        .push = 0.9F, .from = 1, .until = 100000, .start_dps = -60.0F, .dps_a_step = -1.0F};
    const int steps = steps_to_disarm(guard, {AxisPlan{}, AxisPlan{}, yaw}, 1000);
    CHECK(steps > 75);
    CHECK(steps <= kOnce);
}

TEST_CASE("runaway: 10 deg/s the way of the push in the 75 ms is answering, and less isn't",
          "[runaway]") {
    // 0.2 a step is 15 deg/s in each 75 ms: let off every time.
    fc::RunawayGuard enough;
    CHECK(steps_to_disarm(enough, {AxisPlan{}, AxisPlan{}, yaw_answering(0.2F)}, 1000) == 1001);
    // 0.1 a step is 7.5: not answering. Not against it either, so it gets the 75 ms once more,
    // and no more than that.
    fc::RunawayGuard slow;
    const int steps = steps_to_disarm(slow, {AxisPlan{}, AxisPlan{}, yaw_answering(0.1F)}, 1000);
    CHECK(steps > kOnce);
    CHECK(steps <= kTwice);
}

TEST_CASE("runaway: 25 deg/s the other way in the 75 ms is a runaway, and less gets one more",
          "[runaway]") {
    // 0.4 a step the wrong way is 30 deg/s in 75 ms: no more time.
    fc::RunawayGuard against;
    CHECK(steps_to_disarm(against, {AxisPlan{}, AxisPlan{}, yaw_against(0.4F)}, 1000) <= kOnce);
    // 0.2 a step is 15: it might yet be motors coming round. One more 75 ms, then disarmed.
    fc::RunawayGuard unclear;
    const int steps = steps_to_disarm(unclear, {AxisPlan{}, AxisPlan{}, yaw_against(0.2F)}, 1000);
    CHECK(steps > kOnce);
    CHECK(steps <= kTwice);
}

TEST_CASE("runaway: a quad that hardly moved, then answers in the 75 ms more, is let off",
          "[runaway]") {
    // Yaw's rate holds at 60 deg/s for the first 80 ms, as with motors that take that long to
    // come round, then climbs 1 deg/s a step.
    fc::RunawayGuard guard;
    const auto late_to_answer = [](int step) {
        return 60.0F + static_cast<float>(std::max(step - 80, 0));
    };
    CHECK(steps_to_disarm_on_yaw(guard, late_to_answer) == 1001);
}

TEST_CASE("runaway: the one more 75 ms is given once", "[runaway]") {
    // Answering for 150 steps, then the rate stays where it is with the push still on. Let off
    // at the end of the first 75 ms, and of the second for what it gained up to step 150. At the
    // end of the third it has hardly moved, and is given a fourth. Then it is disarmed.
    fc::RunawayGuard guard;
    const auto stops_answering = [](int step) {
        return 60.0F + static_cast<float>(std::min(step, 150));
    };
    const int steps = steps_to_disarm_on_yaw(guard, stops_answering);
    CHECK(steps > kThreeTimes);
    CHECK(steps <= kFourTimes);
}

TEST_CASE("runaway: a quad that answers in its 75 ms more has another to come", "[runaway]") {
    // Hardly moving for the first 75 ms, answering in the second (steps 81 to 150), and still
    // from then on: the third 75 ms end with it hardly moved, as the first did. Having answered
    // in between, it is given a fourth.
    fc::RunawayGuard guard;
    const auto answers_once = [](int step) {
        return 60.0F + static_cast<float>(std::clamp(step - 80, 0, 70));
    };
    const int steps = steps_to_disarm_on_yaw(guard, answers_once);
    CHECK(steps > kThreeTimes);
    CHECK(steps <= kFourTimes);
}

TEST_CASE("runaway: a break in the push, or arming again, and the 75 ms more are still to give",
          "[runaway]") {
    // 100 ms of a push the quad doesn't answer: into its 75 ms more.
    const auto into_its_time_more = [](fc::RunawayGuard& guard) {
        for (int i = 0; i < 100; ++i) {
            REQUIRE_FALSE(guard.update(roll_push(0.7F), kRolling, 0.3F, kCentred, kDt));
        }
    };
    fc::RunawayGuard broken;
    into_its_time_more(broken);
    REQUIRE_FALSE(broken.update(roll_push(0.5F), kRolling, 0.3F, kCentred, kDt));
    CHECK(steps_to_disarm(broken, roll_push(0.7F), kRolling) > kOnce);

    fc::RunawayGuard rearmed;
    into_its_time_more(rearmed);
    rearmed.on_arm();
    CHECK(steps_to_disarm(rearmed, roll_push(0.7F), kRolling) > kOnce);
}

TEST_CASE("runaway: every axis pushed for half the time must have answered", "[runaway]") {
    // Yaw answers all the while. Roll is pushed hard for 40 of the 75 ms and goes the other way:
    // a quad that answers on one axis and runs away on another is running away.
    const AxisPlan roll_wrong{
        .push = 0.9F, .from = 1, .until = 41, .start_dps = 0.0F, .dps_a_step = -5.0F};
    fc::RunawayGuard guard;
    CHECK(steps_to_disarm(guard, {roll_wrong, AxisPlan{}, yaw_answering(1.0F)}, 1000) <= kOnce);

    // Roll answering in those 40 ms, and done before the 75 are up, as the quick axes are.
    const AxisPlan roll_right{
        .push = 0.9F, .from = 1, .until = 41, .start_dps = 0.0F, .dps_a_step = 5.0F};
    fc::RunawayGuard sound;
    CHECK(steps_to_disarm(sound, {roll_right, AxisPlan{}, yaw_answering(1.0F)}, 1000) == 1001);
}

TEST_CASE("runaway: an axis pushed only briefly doesn't decide it", "[runaway]") {
    // Roll past the trigger for 10 ms, its rate dipping meanwhile: not what the clock ran on.
    const AxisPlan roll_blip{
        .push = 0.9F, .from = 1, .until = 11, .start_dps = 0.0F, .dps_a_step = -5.0F};
    fc::RunawayGuard guard;
    CHECK(steps_to_disarm(guard, {roll_blip, AxisPlan{}, yaw_answering(1.0F)}, 1000) == 1001);
}

TEST_CASE("runaway: a push that goes from axis to axis is answered by none", "[runaway]") {
    // With the IMU turned 90 degrees the push goes round from one axis to the next. Each is
    // pushed for a third of the time here, and its rate rises while it is: still disarmed, and
    // with no more time.
    fc::RunawayGuard guard;
    std::array<float, 3> rate{20.0F, 20.0F, 60.0F};
    int steps = 0;
    bool disarm = false;
    while (steps < 1000 && !disarm) {
        const auto pushed = static_cast<std::size_t>((steps / 25) % 3);
        std::array<fc::PidTerms, 3> pid{};
        pid[pushed].p = 0.9F;
        rate[pushed] += 3.0F;
        disarm = guard.update(pid, {.x = rate[0], .y = rate[1], .z = rate[2]}, 0.3F, kCentred, kDt);
        ++steps;
    }
    CHECK(steps > 75);
    CHECK(steps <= kOnce);
}

TEST_CASE("runaway: with answer_dps 0 nothing is let off or given longer, as on Betaflight",
          "[runaway]") {
    fc::RunawayGuard answering({.answer_dps = 0.0F});
    CHECK(steps_to_disarm(answering, {AxisPlan{}, AxisPlan{}, yaw_answering(1.0F)}, 1000) <= kOnce);
    fc::RunawayGuard steady({.answer_dps = 0.0F});
    const int steps = steps_to_disarm(steady, roll_push(0.7F), kRolling);
    CHECK(steps > 75);
    CHECK(steps <= kOnce);
}

TEST_CASE("runaway: limits that aren't numbers let nothing off and give no more time",
          "[runaway]") {
    const float nan = std::nanf("");
    fc::RunawayGuard no_answer({.answer_dps = nan});
    CHECK(steps_to_disarm(no_answer, {AxisPlan{}, AxisPlan{}, yaw_answering(1.0F)}, 1000) <= kOnce);
    fc::RunawayGuard no_against({.against_dps = nan});
    CHECK(steps_to_disarm(no_against, roll_push(0.7F), kRolling) <= kOnce);
    // An answering quad is still let off: against_dps is only about the one that isn't.
    fc::RunawayGuard still_answers({.against_dps = nan});
    CHECK(steps_to_disarm(still_answers, {AxisPlan{}, AxisPlan{}, yaw_answering(1.0F)}, 1000) ==
          1001);
}
