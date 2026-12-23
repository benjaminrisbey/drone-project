#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/math.hpp>

#include <limits>

using Catch::Matchers::WithinAbs;

TEST_CASE("degrees and radians convert both ways", "[math]") {
    CHECK_THAT(fc::deg_to_rad(180.0F), WithinAbs(3.14159265, 1e-6));
    CHECK_THAT(fc::rad_to_deg(fc::deg_to_rad(37.5F)), WithinAbs(37.5, 1e-4));
}

TEST_CASE("conversions work at compile time", "[math]") {
    static constexpr float kZero = fc::deg_to_rad(0.0F);
    STATIC_REQUIRE(kZero == 0.0F);
}

TEST_CASE("held_within keeps a value inside plus or minus the limit", "[math]") {
    CHECK(fc::held_within(0.2F, 0.5F) == 0.2F);
    CHECK(fc::held_within(-0.2F, 0.5F) == -0.2F);
    CHECK(fc::held_within(0.7F, 0.5F) == 0.5F);
    CHECK(fc::held_within(-0.7F, 0.5F) == -0.5F);
    CHECK(fc::held_within(0.5F, 0.5F) == 0.5F);
}

TEST_CASE("held_within with a limit of 0, below 0 or not a number gives 0", "[math]") {
    // std::clamp(value, -limit, limit) is undefined for these: its bounds are the wrong way round.
    CHECK(fc::held_within(0.7F, 0.0F) == 0.0F);
    CHECK(fc::held_within(0.7F, -0.5F) == 0.0F);
    CHECK(fc::held_within(-0.7F, -0.5F) == 0.0F);
    CHECK(fc::held_within(0.2F, -0.5F) == 0.0F);
    CHECK(fc::held_within(0.7F, std::numeric_limits<float>::quiet_NaN()) == 0.0F);
    CHECK(fc::held_within(0.7F, -std::numeric_limits<float>::infinity()) == 0.0F);
}

TEST_CASE("held_within works at compile time", "[math]") {
    static constexpr float kHeld = fc::held_within(3.0F, 1.0F);
    STATIC_REQUIRE(kHeld == 1.0F);
}
