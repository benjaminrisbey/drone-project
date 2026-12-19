#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/types.hpp>

#include <sim/radio.hpp>

#include <array>
#include <vector>

using Catch::Matchers::WithinAbs;

// The radio's axes to the pilot's input (radio.hpp). The Boxer sends the same channels in one
// order over USB and in another over Bluetooth (its ExpressLRS module's BLE Joystick mode), so the
// layout says which axis is which stick or switch.

namespace {

// The Boxer with the PROJECT model: over USB the axes are roll, pitch, throttle, yaw, ARM, MODE;
// over Bluetooth roll, pitch, ARM, throttle, yaw, MODE.
constexpr sim::AxisLayout kUsb{};
constexpr sim::AxisLayout kBluetooth{
    .roll = 0, .pitch = 1, .throttle = 3, .yaw = 4, .arm = 2, .mode = 5};

void check_same(const fc::RcInput& a, const fc::RcInput& b) {
    CHECK(a.roll == b.roll);
    CHECK(a.pitch == b.pitch);
    CHECK(a.yaw == b.yaw);
    CHECK(a.throttle == b.throttle);
    CHECK(a.arm_switch == b.arm_switch);
    CHECK(a.rth_switch == b.rth_switch);
    CHECK(a.mode == b.mode);
    CHECK(a.link_ok == b.link_ok);
}

} // namespace

TEST_CASE("radio: the default layout reads the axes as the six-axis call takes them", "[radio]") {
    const std::array<float, 6> axes{0.5F, -0.25F, 0.2F, 0.75F, 1.0F, -1.0F};
    check_same(sim::rc_input_from_axes(axes, kUsb),
               sim::rc_input_from_axes(0.5F, -0.25F, 0.75F, 0.2F, 1.0F, -1.0F));
}

TEST_CASE("radio: the Boxer gives the same input over USB and over Bluetooth", "[radio]") {
    // Right roll, a little forward pitch, some left yaw, a third throttle, armed, acro (MODE in
    // the middle).
    const float roll = 0.6F;
    const float pitch = 0.2F;
    const float yaw = -0.3F;
    const float throttle = -0.33F;
    const float arm = 1.0F;
    const float mode = 0.0F;
    const std::array<float, 6> usb{roll, pitch, throttle, yaw, arm, mode};
    const std::array<float, 6> bluetooth{roll, pitch, arm, throttle, yaw, mode};

    const fc::RcInput a = sim::rc_input_from_axes(usb, kUsb);
    const fc::RcInput b = sim::rc_input_from_axes(bluetooth, kBluetooth);
    check_same(a, b);
    CHECK(a.roll > 0.0F);
    CHECK(a.pitch > 0.0F);
    CHECK(a.yaw < 0.0F);
    CHECK_THAT(a.throttle, WithinAbs(0.335, 1e-6));
    CHECK(a.arm_switch);
    CHECK(a.mode == fc::Mode::Acro);
    CHECK(a.link_ok);

    // Read with the wrong layout, the Bluetooth axes put the ARM switch on the throttle.
    CHECK(sim::rc_input_from_axes(bluetooth, kUsb).throttle == 1.0F);
}

TEST_CASE("radio: the MODE switch flies angle mode down, and acro in the middle and up, as "
          "Betaflight is set up on the real quad",
          "[radio]") {
    const auto mode_at = [](float position) {
        return sim::rc_input_from_axes(0.0F, 0.0F, 0.0F, -1.0F, -1.0F, position);
    };
    CHECK(mode_at(-1.0F).mode == fc::Mode::Angle);
    CHECK(mode_at(0.0F).mode == fc::Mode::Acro);
    CHECK(mode_at(1.0F).mode == fc::Mode::Acro);
    CHECK_FALSE(mode_at(-1.0F).rth_switch);
    CHECK_FALSE(mode_at(0.0F).rth_switch);
    CHECK(mode_at(1.0F).rth_switch);
}

TEST_CASE("radio: an axis the joystick doesn't have reads 0, but MODE reads down", "[radio]") {
    // Four axes: no ARM or MODE switch, so not armed, and angle mode (MODE down).
    const std::vector<float> four{0.0F, 0.0F, -1.0F, 0.0F};
    const fc::RcInput rc = sim::rc_input_from_axes(four, kUsb);
    CHECK(rc.throttle == 0.0F);
    CHECK_FALSE(rc.arm_switch);
    CHECK(rc.mode == fc::Mode::Angle);
    CHECK_FALSE(rc.rth_switch);

    const sim::AxisLayout nowhere{.roll = -1, .pitch = 6, .throttle = 0, .yaw = 0, .arm = 0};
    const std::array<float, 6> full{1.0F, 1.0F, 1.0F, 1.0F, 1.0F, 1.0F};
    const fc::RcInput none = sim::rc_input_from_axes(full, nowhere);
    CHECK(none.roll == 0.0F);
    CHECK(none.pitch == 0.0F);
    CHECK(none.yaw == 1.0F);
}
