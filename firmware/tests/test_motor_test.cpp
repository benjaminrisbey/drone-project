// The settings page's motor test (firmware/core/motor_test.hpp): how far it spins a motor, and
// everything that stops it.

#include <fw/motor_test.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <limits>

namespace {

constexpr std::array<float, 4> kStopped{0.0F, 0.0F, 0.0F, 0.0F};
constexpr std::array<float, 4> kSome{0.05F, 0.0F, 0.1F, 0.15F};

} // namespace

TEST_CASE("No test runs until one is asked for") {
    fw::MotorTest test;
    CHECK_FALSE(test.commands(0, true));
}

TEST_CASE("Asked values within the limit are used as they are") {
    fw::MotorTest test;
    CHECK(test.request(kSome, 1000) == kSome);
    const auto commands = test.commands(1000, true);
    REQUIRE(commands);
    CHECK(*commands == kSome);
}

TEST_CASE("A value over the limit is held at it; below 0, NaN and -infinity count as 0") {
    fw::MotorTest test;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    CHECK(test.request({1.0F, -0.5F, nan, -inf}, 0) ==
          std::array<float, 4>{fw::MotorTest::kMax, 0.0F, 0.0F, 0.0F});
    CHECK(
        test.request({inf, 0.2F, 0.150001F, 0.0F}, 0) ==
        std::array<float, 4>{fw::MotorTest::kMax, fw::MotorTest::kMax, fw::MotorTest::kMax, 0.0F});
}

TEST_CASE("A request holds for half a second, then the test is over") {
    fw::MotorTest test;
    (void)test.request(kSome, 1000);
    CHECK(test.commands(1499, true));
    CHECK_FALSE(test.commands(1500, true));
    CHECK_FALSE(test.commands(1501, true));
}

TEST_CASE("Each new request holds for another half second") {
    fw::MotorTest test;
    (void)test.request(kSome, 1000);
    (void)test.request(kStopped, 1400);
    const auto commands = test.commands(1899, true);
    REQUIRE(commands);
    CHECK(*commands == kStopped);
    CHECK_FALSE(test.commands(1900, true));
}

TEST_CASE("A request stamped just after the loop's time still counts as new") {
    fw::MotorTest test;
    (void)test.request(kSome, 1001); // it came in during this pass of the loop, a tick later
    CHECK(test.commands(1000, true));
}

TEST_CASE("The half second is timed right across the millisecond count's wrap") {
    fw::MotorTest test;
    (void)test.request(kSome, 0xFFFFFF00U);
    CHECK(test.commands(0x000000F3U, true)); // 499 ms later
    CHECK_FALSE(test.commands(0x000000F4U, true));
}

TEST_CASE("Arming ends the test, and disarming again doesn't bring it back") {
    fw::MotorTest test;
    (void)test.request(kSome, 1000);
    CHECK_FALSE(test.commands(1010, false));
    CHECK_FALSE(test.commands(1020, true));
}

TEST_CASE("stop() ends the test at once; a new request starts it again") {
    fw::MotorTest test;
    (void)test.request(kSome, 1000);
    test.stop();
    CHECK_FALSE(test.commands(1000, true));
    (void)test.request(kSome, 1100);
    CHECK(test.commands(1100, true));
}
