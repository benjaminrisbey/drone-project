#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/types.hpp>
#include <fc/vec3.hpp>

#include <sim/quad.hpp>
#include <sim/sim_runner.hpp>
#include <sim/unreal_frames.hpp>

#include <array>
#include <cmath>
#include <numbers>

using Catch::Matchers::WithinAbs;

// The conversions between our frames and Unreal's (unreal_frames.hpp), checked as a pilot would
// see them: rolled right, the quad's right side is lower; pitched up, its nose is higher; yawed
// right, it has turned clockwise seen from above.
//
// To see what Unreal will draw, the tests rotate vectors by the converted quaternion as Unreal's
// FQuat::RotateVector does: v + 2w (q x v) + 2 q x (q x v), with the ordinary cross product. That
// is fc::rotate's formula, so fc::rotate run on Unreal's numbers gives Unreal's answer.

namespace {

fc::Vec3 as_vec3(sim::UnrealVector v) {
    return {.x = v.x, .y = v.y, .z = v.z};
}

sim::UnrealVector rotate(sim::UnrealQuat q, sim::UnrealVector v) {
    const fc::Vec3 r = fc::rotate(fc::Quat{.w = q.w, .x = q.x, .y = q.y, .z = q.z}, as_vec3(v));
    return {.x = r.x, .y = r.y, .z = r.z};
}

// Turns by `rates` (radians per second, about the body's own axes) for dt seconds, in Unreal's
// numbers: the same algebra as fc::integrate.
sim::UnrealQuat integrate(sim::UnrealQuat q, sim::UnrealVector rates, float dt) {
    const fc::Quat r =
        fc::integrate(fc::Quat{.w = q.w, .x = q.x, .y = q.y, .z = q.z}, as_vec3(rates), dt);
    return {.x = r.x, .y = r.y, .z = r.z, .w = r.w};
}

// The quad's right arm, 11 cm long, and its nose, 10 cm ahead: on the quad, in Unreal's axes.
constexpr sim::UnrealVector kRightArmCm{.x = 0.0F, .y = 11.0F, .z = 0.0F};
constexpr sim::UnrealVector kNoseCm{.x = 10.0F, .y = 0.0F, .z = 0.0F};

fc::Quat attitude(float roll_deg, float pitch_deg, float yaw_deg) {
    return fc::from_euler({.roll_rad = fc::deg_to_rad(roll_deg),
                           .pitch_rad = fc::deg_to_rad(pitch_deg),
                           .yaw_rad = fc::deg_to_rad(yaw_deg)});
}

double cos_deg(double deg) {
    return std::cos(deg * std::numbers::pi / 180.0);
}

double sin_deg(double deg) {
    return std::sin(deg * std::numbers::pi / 180.0);
}

void check_vec(sim::UnrealVector v, double x, double y, double z, double margin) {
    CHECK_THAT(v.x, WithinAbs(x, margin));
    CHECK_THAT(v.y, WithinAbs(y, margin));
    CHECK_THAT(v.z, WithinAbs(z, margin));
}

} // namespace

// ---------------------------------------------------------------------------
// Positions and velocities
// ---------------------------------------------------------------------------

TEST_CASE("to_unreal puts the take-off pad at Unreal's origin", "[unreal_frames]") {
    check_vec(sim::to_unreal(sim::QuadState{}.position_m), 0.0, 0.0, 0.0, 0.0);
    // And a new simulation starts there.
    const sim::SimRunner runner;
    check_vec(sim::to_unreal(runner.snapshot().quad.position_m), 0.0, 0.0, 0.0, 0.0);
}

TEST_CASE("to_unreal turns metres north, east and up into centimetres along X, Y and Z",
          "[unreal_frames]") {
    check_vec(sim::to_unreal(fc::Vec3{.x = 1.0F, .y = 0.0F, .z = 0.0F}), 100.0, 0.0, 0.0, 1e-4);
    check_vec(sim::to_unreal(fc::Vec3{.x = 0.0F, .y = 1.0F, .z = 0.0F}), 0.0, 100.0, 0.0, 1e-4);
    // 2 m up is z = -2 in North-East-Down.
    check_vec(sim::to_unreal(fc::Vec3{.x = 0.0F, .y = 0.0F, .z = -2.0F}), 0.0, 0.0, 200.0, 1e-4);
    // A velocity converts the same way: sinking at 3 m/s is -300 cm/s along Unreal's Z.
    check_vec(sim::to_unreal(fc::Vec3{.x = 0.0F, .y = 0.0F, .z = 3.0F}), 0.0, 0.0, -300.0, 1e-4);
}

TEST_CASE("to_unreal keeps distances, in centimetres", "[unreal_frames]") {
    const fc::Vec3 v{.x = 1.0F, .y = -2.0F, .z = 2.0F}; // 3 m long
    CHECK_THAT(fc::length(as_vec3(sim::to_unreal(v))), WithinAbs(300.0, 1e-4));
}

TEST_CASE("from_unreal undoes to_unreal", "[unreal_frames]") {
    const fc::Vec3 v{.x = 1.5F, .y = -2.0F, .z = -3.25F};
    const fc::Vec3 back = sim::from_unreal(sim::to_unreal(v));
    CHECK_THAT(back.x, WithinAbs(1.5, 1e-6));
    CHECK_THAT(back.y, WithinAbs(-2.0, 1e-6));
    CHECK_THAT(back.z, WithinAbs(-3.25, 1e-6));
    // 250 cm up Unreal's Z is 2.5 m up: z = -2.5.
    CHECK_THAT(sim::from_unreal({.x = 0.0F, .y = 0.0F, .z = 250.0F}).z, WithinAbs(-2.5, 1e-6));
}

TEST_CASE("direction_from_unreal: up in Unreal is up in North-East-Down, still a unit vector",
          "[unreal_frames]") {
    const fc::Vec3 up = sim::direction_from_unreal({.x = 0.0F, .y = 0.0F, .z = 1.0F});
    CHECK(up.z == -1.0F);
    const fc::Vec3 north_east = sim::direction_from_unreal({.x = 0.6F, .y = 0.8F, .z = 0.0F});
    CHECK(north_east.x == 0.6F);
    CHECK(north_east.y == 0.8F);
    CHECK_THAT(fc::length(sim::direction_from_unreal({.x = 0.0F, .y = 0.6F, .z = -0.8F})),
               WithinAbs(1.0, 1e-6));
}

// ---------------------------------------------------------------------------
// Attitude
// ---------------------------------------------------------------------------

TEST_CASE("to_unreal leaves a level quad facing north unrotated", "[unreal_frames]") {
    const sim::UnrealQuat q = sim::to_unreal(fc::Quat{});
    CHECK(q.x == 0.0F);
    CHECK(q.y == 0.0F);
    CHECK(q.z == 0.0F);
    CHECK(q.w == 1.0F);
}

TEST_CASE("to_unreal: a quad rolled right has its right side down in Unreal", "[unreal_frames]") {
    const sim::UnrealQuat q = sim::to_unreal(attitude(30.0F, 0.0F, 0.0F));
    // Its right arm tips down by sin 30 of its length, and its nose stays where it was.
    check_vec(rotate(q, kRightArmCm), 0.0, 11.0 * cos_deg(30.0), -5.5, 1e-4);
    check_vec(rotate(q, kNoseCm), 10.0, 0.0, 0.0, 1e-4);
}

TEST_CASE("to_unreal: a quad pitched up has its nose up in Unreal", "[unreal_frames]") {
    const sim::UnrealQuat q = sim::to_unreal(attitude(0.0F, 20.0F, 0.0F));
    check_vec(rotate(q, kNoseCm), 10.0 * cos_deg(20.0), 0.0, 10.0 * sin_deg(20.0), 1e-4);
    check_vec(rotate(q, kRightArmCm), 0.0, 11.0, 0.0, 1e-4);
}

TEST_CASE("to_unreal: a quad yawed right has turned clockwise seen from above in Unreal",
          "[unreal_frames]") {
    // Seen from above, with north (X) up the page and east (Y) to the right, turning from north
    // towards east is clockwise: the nose swings towards +Y, and stays level.
    const sim::UnrealQuat q = sim::to_unreal(attitude(0.0F, 0.0F, 30.0F));
    check_vec(rotate(q, kNoseCm), 10.0 * cos_deg(30.0), 5.0, 0.0, 1e-4);
    // A quarter turn right faces east.
    check_vec(rotate(sim::to_unreal(attitude(0.0F, 0.0F, 90.0F)), kNoseCm), 0.0, 10.0, 0.0, 1e-4);
}

TEST_CASE("to_unreal draws every point on the quad where the physics has it", "[unreal_frames]") {
    // A point on the quad, placed in Unreal from the converted position and attitude, must land
    // where the physics puts it, converted. A wrong sign in the quaternion would put the props
    // somewhere else at some attitude or other.
    const auto [roll_deg, pitch_deg, yaw_deg] = GENERATE(table<float, float, float>({
        {30.0F, 0.0F, 0.0F},
        {0.0F, -40.0F, 0.0F},
        {0.0F, 0.0F, 135.0F},
        {25.0F, 15.0F, -60.0F},
        {-120.0F, 50.0F, 170.0F},
        {170.0F, -80.0F, 10.0F},
    }));
    CAPTURE(roll_deg, pitch_deg, yaw_deg);
    const fc::Quat q = attitude(roll_deg, pitch_deg, yaw_deg);
    const fc::Vec3 position_m{.x = 12.0F, .y = -3.5F, .z = -4.0F};
    constexpr std::array<fc::Vec3, 3> kOnQuadM{{
        {.x = 0.078F, .y = 0.078F, .z = 0.0F},  // a motor
        {.x = 0.06F, .y = 0.0F, .z = -0.02F},   // the FPV camera
        {.x = -0.05F, .y = -0.02F, .z = 0.03F}, // somewhere underneath
    }};
    for (const fc::Vec3& body_m : kOnQuadM) {
        const sim::UnrealVector physics = sim::to_unreal(position_m + fc::rotate(q, body_m));
        const sim::UnrealVector p = sim::to_unreal(position_m);
        const sim::UnrealVector offset = rotate(sim::to_unreal(q), sim::to_unreal(body_m));
        check_vec(physics, p.x + offset.x, p.y + offset.y, p.z + offset.z, 1e-3);
    }
}

// ---------------------------------------------------------------------------
// Body rates
// ---------------------------------------------------------------------------

TEST_CASE("to_unreal_rates turns the quad in Unreal the way the physics turns it",
          "[unreal_frames]") {
    // Turning at the converted rates, in Unreal's numbers, must give the converted attitude.
    const fc::Vec3 rates_rps = GENERATE(
        fc::Vec3{.x = 3.0F, .y = 0.0F, .z = 0.0F}, fc::Vec3{.x = 0.0F, .y = -2.0F, .z = 0.0F},
        fc::Vec3{.x = 0.0F, .y = 0.0F, .z = 4.0F}, fc::Vec3{.x = 1.5F, .y = 2.5F, .z = -1.0F});
    CAPTURE(rates_rps.x, rates_rps.y, rates_rps.z);
    const fc::Quat start = attitude(20.0F, -10.0F, 75.0F);
    constexpr float kDt = 0.05F;
    const sim::UnrealQuat physics = sim::to_unreal(fc::integrate(start, rates_rps, kDt));
    const sim::UnrealQuat unreal =
        integrate(sim::to_unreal(start), sim::to_unreal_rates(rates_rps), kDt);
    CHECK_THAT(unreal.x, WithinAbs(physics.x, 1e-5));
    CHECK_THAT(unreal.y, WithinAbs(physics.y, 1e-5));
    CHECK_THAT(unreal.z, WithinAbs(physics.z, 1e-5));
    CHECK_THAT(unreal.w, WithinAbs(physics.w, 1e-5));
}

TEST_CASE("to_unreal_rates: yawing right is a positive turn about Unreal's Z, rolling right a "
          "negative one about X",
          "[unreal_frames]") {
    // In Unreal's left-handed axes a positive turn about up (Z) swings X towards Y: clockwise
    // seen from above, as yawing right does. A positive turn about X lifts Y: the right side up.
    const sim::UnrealVector yaw = sim::to_unreal_rates({.x = 0.0F, .y = 0.0F, .z = 1.0F});
    check_vec(yaw, 0.0, 0.0, 1.0, 0.0);
    const sim::UnrealVector roll = sim::to_unreal_rates({.x = 1.0F, .y = 0.0F, .z = 0.0F});
    check_vec(roll, -1.0, 0.0, 0.0, 0.0);
    const sim::UnrealVector pitch = sim::to_unreal_rates({.x = 0.0F, .y = 1.0F, .z = 0.0F});
    check_vec(pitch, 0.0, -1.0, 0.0, 0.0);
}
