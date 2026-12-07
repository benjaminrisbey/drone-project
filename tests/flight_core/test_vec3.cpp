#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/vec3.hpp>

#include <cmath>

using Catch::Matchers::WithinAbs;

// Expected values are worked out by hand from the definitions in vec3.hpp, never copied from what
// the code returns.

namespace {

void check_vec3(fc::Vec3 v, double x, double y, double z) {
    CHECK_THAT(v.x, WithinAbs(x, 1e-6));
    CHECK_THAT(v.y, WithinAbs(y, 1e-6));
    CHECK_THAT(v.z, WithinAbs(z, 1e-6));
}

constexpr fc::Vec3 kX{.x = 1.0F, .y = 0.0F, .z = 0.0F};
constexpr fc::Vec3 kY{.x = 0.0F, .y = 1.0F, .z = 0.0F};
constexpr fc::Vec3 kZ{.x = 0.0F, .y = 0.0F, .z = 1.0F};

} // namespace

// ---------------------------------------------------------------------------
// Operators: component by component
// ---------------------------------------------------------------------------

TEST_CASE("vec3 addition and subtraction work component by component", "[vec3]") {
    const fc::Vec3 a{.x = 1.0F, .y = 2.0F, .z = 3.0F};
    const fc::Vec3 b{.x = -4.0F, .y = 0.5F, .z = 2.0F};
    check_vec3(a + b, -3.0, 2.5, 5.0);
    check_vec3(a - b, 5.0, 1.5, 1.0);
    check_vec3(b - a, -5.0, -1.5, -1.0);
}

TEST_CASE("vec3 negation flips every component", "[vec3]") {
    check_vec3(-fc::Vec3{.x = 1.0F, .y = -2.0F, .z = 0.0F}, -1.0, 2.0, 0.0);
}

TEST_CASE("vec3 scales by a float from either side and divides by one", "[vec3]") {
    const fc::Vec3 a{.x = 1.0F, .y = -2.0F, .z = 3.0F};
    check_vec3(a * 2.0F, 2.0, -4.0, 6.0);
    check_vec3(2.0F * a, 2.0, -4.0, 6.0);
    check_vec3(a * 0.0F, 0.0, 0.0, 0.0);
    check_vec3(a / 2.0F, 0.5, -1.0, 1.5);
}

TEST_CASE("vec3 compound assignments change the left operand", "[vec3]") {
    fc::Vec3 v{.x = 1.0F, .y = 2.0F, .z = 3.0F};
    v += fc::Vec3{.x = 1.0F, .y = 1.0F, .z = 1.0F};
    check_vec3(v, 2.0, 3.0, 4.0);
    v -= fc::Vec3{.x = 2.0F, .y = 0.0F, .z = 1.0F};
    check_vec3(v, 0.0, 3.0, 3.0);
    v *= -2.0F;
    check_vec3(v, 0.0, -6.0, -6.0);
}

// ---------------------------------------------------------------------------
// Products
// ---------------------------------------------------------------------------

TEST_CASE("vec3 dot product multiplies matching components and adds them", "[vec3]") {
    CHECK(fc::dot({.x = 1.0F, .y = 2.0F, .z = 3.0F}, {.x = 4.0F, .y = -5.0F, .z = 6.0F}) == 12.0F);
    CHECK(fc::dot(kX, kY) == 0.0F); // perpendicular
    CHECK(fc::dot({.x = 2.0F, .y = 3.0F, .z = 6.0F}, {.x = 2.0F, .y = 3.0F, .z = 6.0F}) == 49.0F);
}

TEST_CASE("vec3 cross product follows the right-hand rule", "[vec3]") {
    check_vec3(fc::cross(kX, kY), 0.0, 0.0, 1.0);
    check_vec3(fc::cross(kY, kZ), 1.0, 0.0, 0.0);
    check_vec3(fc::cross(kZ, kX), 0.0, 1.0, 0.0);
    check_vec3(fc::cross(kY, kX), 0.0, 0.0, -1.0); // swapping the order flips the sign
}

TEST_CASE("vec3 cross product is perpendicular to both inputs and zero for parallel ones",
          "[vec3]") {
    const fc::Vec3 a{.x = 1.0F, .y = 2.0F, .z = -3.0F};
    const fc::Vec3 b{.x = -4.0F, .y = 0.5F, .z = 2.0F};
    const fc::Vec3 c = fc::cross(a, b);
    // (2*2 - (-3)*0.5, (-3)*(-4) - 1*2, 1*0.5 - 2*(-4))
    check_vec3(c, 5.5, 10.0, 8.5);
    CHECK_THAT(fc::dot(c, a), WithinAbs(0.0, 1e-5));
    CHECK_THAT(fc::dot(c, b), WithinAbs(0.0, 1e-5));
    check_vec3(fc::cross(a, a * 3.0F), 0.0, 0.0, 0.0);
}

TEST_CASE("vec3 elementwise product and quotient act on each component alone", "[vec3]") {
    const fc::Vec3 a{.x = 1.0F, .y = 2.0F, .z = 3.0F};
    const fc::Vec3 b{.x = 4.0F, .y = -5.0F, .z = 0.5F};
    check_vec3(fc::elementwise_product(a, b), 4.0, -10.0, 1.5);
    check_vec3(fc::elementwise_quotient(a, b), 0.25, -0.4, 6.0);
}

// ---------------------------------------------------------------------------
// Length and direction
// ---------------------------------------------------------------------------

TEST_CASE("vec3 length is the straight-line size", "[vec3]") {
    CHECK_THAT(fc::length({.x = 3.0F, .y = 4.0F, .z = 12.0F}), WithinAbs(13.0, 1e-6));
    CHECK_THAT(fc::length({.x = -3.0F, .y = -4.0F, .z = 0.0F}), WithinAbs(5.0, 1e-6));
    CHECK(fc::length({}) == 0.0F);
}

TEST_CASE("vec3 normalized keeps the direction at length 1", "[vec3]") {
    const fc::Vec3 n = fc::normalized({.x = 0.0F, .y = -3.0F, .z = 4.0F});
    check_vec3(n, 0.0, -0.6, 0.8);
    CHECK_THAT(fc::length(n), WithinAbs(1.0, 1e-6));
    check_vec3(fc::normalized({.x = 0.0F, .y = 0.0F, .z = -7.0F}), 0.0, 0.0, -1.0);
}

TEST_CASE("vec3 normalized leaves a zero vector at zero instead of NaN", "[vec3]") {
    const fc::Vec3 n = fc::normalized({});
    CHECK(n.x == 0.0F);
    CHECK(n.y == 0.0F);
    CHECK(n.z == 0.0F);
    const fc::Vec3 tiny = fc::normalized({.x = 1e-30F, .y = 0.0F, .z = 0.0F});
    CHECK_FALSE(std::isnan(tiny.x));
}

TEST_CASE("vec3 arithmetic works at compile time", "[vec3]") {
    STATIC_REQUIRE(fc::dot(kX + kY, kY) == 1.0F);
    STATIC_REQUIRE(fc::cross(kX, kY).z == 1.0F);
}
