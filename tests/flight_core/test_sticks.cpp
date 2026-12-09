#include <catch2/catch_test_macros.hpp>

#include <fc/sticks.hpp>
#include <fc/types.hpp>

// Roadmap A1.5. The sticks (from A1.1: roll right, pitch forward, yaw right all read +1) as a
// demand about each body axis: x roll right, y nose up, z clockwise.

TEST_CASE("stick demand passes roll and yaw straight through", "[stick demand]") {
    fc::RcInput rc;
    rc.roll = 0.4F;
    rc.yaw = -0.7F;
    const fc::Vec3 d = fc::stick_demand(rc);
    CHECK(d.x == 0.4F);
    CHECK(d.z == -0.7F);
}

TEST_CASE("stick demand turns pitch forward into nose down", "[stick demand]") {
    fc::RcInput rc;
    rc.pitch = 1.0F; // stick pushed fully forward
    CHECK(fc::stick_demand(rc).y == -1.0F);
    rc.pitch = -0.3F; // pulled back a little: nose up
    CHECK(fc::stick_demand(rc).y == 0.3F);
}

TEST_CASE("stick demand is zero with the sticks centred, whatever the throttle and switches",
          "[stick demand]") {
    fc::RcInput rc;
    rc.throttle = 0.8F;
    rc.arm_switch = true;
    rc.mode = fc::Mode::Acro;
    const fc::Vec3 d = fc::stick_demand(rc);
    CHECK(d.x == 0.0F);
    CHECK(d.y == 0.0F);
    CHECK(d.z == 0.0F);
}

TEST_CASE("stick demand works at compile time", "[stick demand]") {
    STATIC_REQUIRE(fc::stick_demand(fc::RcInput{.roll = 0.5F}).x == 0.5F);
}
