#include <catch2/catch_test_macros.hpp>

#include <fc/runaway.hpp>

#include <array>
#include <cmath>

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

// Flies steadily (no push, the throttle at `throttle`, sticks as given) for `seconds`.
void fly_steadily(fc::RunawayGuard& guard, float seconds, float throttle,
                  fc::Vec3 sticks = kCentred) {
    const auto steps = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 0; i < steps; ++i) {
        REQUIRE_FALSE(guard.update({}, {}, throttle, sticks, kDt));
    }
}

} // namespace

TEST_CASE("runaway: a hard push while turning disarms after 75 ms of it", "[runaway]") {
    fc::RunawayGuard guard;
    REQUIRE(guard.watching());
    const int steps = steps_to_disarm(guard, roll_push(0.7F), kRolling);
    CHECK(steps >= 76); // the step that starts the clock, then 75 ms
    CHECK(steps <= 77);
}

TEST_CASE("runaway: the push counted is P + I + D, before the output limit", "[runaway]") {
    // Betaflight's pidSum: limited only later, in the mixer.
    std::array<fc::PidTerms, 3> pid{};
    pid[1] = {.p = 0.3F, .i = 0.25F, .d = 0.1F, .output = 0.5F};
    fc::RunawayGuard guard;
    CHECK(steps_to_disarm(guard, pid, {.x = 0.0F, .y = -20.0F, .z = 0.0F}) <= 77);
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
    CHECK(steps_to_disarm(yaw, roll_push(0.7F), {.x = 0.0F, .y = 0.0F, .z = 51.0F}) <= 77);
    fc::RunawayGuard pitch;
    CHECK(steps_to_disarm(pitch, roll_push(0.7F), {.x = 0.0F, .y = 16.0F, .z = 0.0F}) <= 77);
}

TEST_CASE("runaway: a break in the push starts the clock again", "[runaway]") {
    fc::RunawayGuard guard;
    for (int i = 0; i < 70; ++i) {
        REQUIRE_FALSE(guard.update(roll_push(0.7F), kRolling, 0.3F, kCentred, kDt));
    }
    REQUIRE_FALSE(guard.update(roll_push(0.5F), kRolling, 0.3F, kCentred, kDt));
    CHECK(steps_to_disarm(guard, roll_push(0.7F), kRolling) >= 76);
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
