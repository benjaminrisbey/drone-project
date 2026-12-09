#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/math.hpp>

using Catch::Matchers::WithinAbs;

TEST_CASE("degrees and radians convert both ways", "[math]") {
    CHECK_THAT(fc::deg_to_rad(180.0F), WithinAbs(3.14159265, 1e-6));
    CHECK_THAT(fc::rad_to_deg(fc::deg_to_rad(37.5F)), WithinAbs(37.5, 1e-4));
}

TEST_CASE("conversions work at compile time", "[math]") {
    static constexpr float kZero = fc::deg_to_rad(0.0F);
    STATIC_REQUIRE(kZero == 0.0F);
}
