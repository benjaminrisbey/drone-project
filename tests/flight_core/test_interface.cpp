#include <catch2/catch_test_macros.hpp>

#include <fc/interface.hpp>
#include <fc/types.hpp>

TEST_CASE("a default attitude command asks for level flight and no thrust", "[interface]") {
    const fc::AttitudeCommand cmd{};
    CHECK(cmd.roll_deg == 0.0F);
    CHECK(cmd.pitch_deg == 0.0F);
    CHECK(cmd.yaw_rate_dps == 0.0F);
    CHECK(cmd.throttle == 0.0F);
}

TEST_CASE("navigation starts idle and not asking for control", "[interface]") {
    const fc::NavStatus status{};
    CHECK_FALSE(status.wants_control);
    CHECK_FALSE(status.healthy);
    CHECK(status.state == fc::NavState::Idle);
}

TEST_CASE("default motor outputs are all off", "[types]") {
    const fc::MotorOutputs out{};
    for (const float m : out.m) {
        CHECK(m == 0.0F);
    }
}
