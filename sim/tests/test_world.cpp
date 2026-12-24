#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/quaternion.hpp>
#include <fc/types.hpp>
#include <fc/vec3.hpp>

#include "flight_helpers.hpp"
#include <sim/quad.hpp>
#include <sim/simulation.hpp>
#include <sim/step_clock.hpp>
#include <sim/world.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>

using Catch::Matchers::WithinAbs;

// A map's triangles (World) and the quad's collisions with them. z points down, so a box standing
// on the ground spans z from minus its height to 0.

namespace {

constexpr float kDt = 0.001F;
constexpr double kR = sim::kQuadRadiusM;
constexpr double kG = 9.80665;
// Where a collision leaves the quad: this far short of just touching (sim::kContactSlopM).
constexpr double kSlop = sim::kContactSlopM;

// The 12 triangles of the box from corner `lo` to corner `hi`.
std::vector<sim::Triangle> box(fc::Vec3 lo, fc::Vec3 hi) {
    const auto corner = [&](int i) {
        return fc::Vec3{.x = (i & 1) != 0 ? hi.x : lo.x,
                        .y = (i & 2) != 0 ? hi.y : lo.y,
                        .z = (i & 4) != 0 ? hi.z : lo.z};
    };
    constexpr std::array<std::array<int, 4>, 6> kFaces{
        {{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 5, 7, 3}}};
    std::vector<sim::Triangle> out;
    for (const auto& f : kFaces) {
        out.push_back({.a = corner(f[0]), .b = corner(f[1]), .c = corner(f[2])});
        out.push_back({.a = corner(f[0]), .b = corner(f[2]), .c = corner(f[3])});
    }
    return out;
}

// A wall 10 m wide and 4 m tall whose south face is at 10 m north, 0.2 m thick.
std::vector<sim::Triangle> wall_ahead() {
    return box({.x = 10.0F, .y = -5.0F, .z = -4.0F}, {.x = 10.2F, .y = 5.0F, .z = 0.0F});
}

sim::QuadState flying(fc::Vec3 position, fc::Vec3 velocity) {
    sim::QuadState s;
    s.position_m = position;
    s.velocity_mps = velocity;
    s.on_ground = false;
    return s;
}

// Steps the body, then the map's collisions, for `seconds` with thrust_n on every motor. Returns
// the hard hits, the harder of the two in a step, in order.
std::vector<sim::HardHit> run(sim::QuadState& s, const sim::World& world, float thrust_n,
                              float seconds) {
    const sim::QuadParams p;
    const std::array<float, 4> thrust{thrust_n, thrust_n, thrust_n, thrust_n};
    std::vector<sim::HardHit> hits;
    const auto steps = std::lround(seconds / kDt);
    for (long i = 0; i < steps; ++i) {
        const std::optional<sim::HardHit> landed = sim::step_body(s, p, thrust, kDt);
        if (const std::optional<sim::HardHit> hit =
                sim::harder(landed, sim::collide(s, p, world, kDt))) {
            hits.push_back(*hit);
        }
    }
    return hits;
}

void check_vec(fc::Vec3 v, double x, double y, double z, double margin) {
    CHECK_THAT(v.x, WithinAbs(x, margin));
    CHECK_THAT(v.y, WithinAbs(y, margin));
    CHECK_THAT(v.z, WithinAbs(z, margin));
}

} // namespace

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

TEST_CASE("world: the nearest point of a triangle is on its face, an edge or a corner", "[world]") {
    const sim::Triangle t{.a = {.x = 0.0F, .y = 0.0F, .z = 0.0F},
                          .b = {.x = 2.0F, .y = 0.0F, .z = 0.0F},
                          .c = {.x = 0.0F, .y = 2.0F, .z = 0.0F}};
    // Off the face: straight onto it.
    check_vec(sim::closest_point(t, {.x = 0.5F, .y = 0.5F, .z = 3.0F}), 0.5, 0.5, 0.0, 1e-6);
    // Beside edge ab: onto the edge.
    check_vec(sim::closest_point(t, {.x = 1.0F, .y = -1.0F, .z = 0.0F}), 1.0, 0.0, 0.0, 1e-6);
    // Beyond corner a, and beyond corner b along ab: the corners.
    check_vec(sim::closest_point(t, {.x = -1.0F, .y = -1.0F, .z = 0.0F}), 0.0, 0.0, 0.0, 1e-6);
    check_vec(sim::closest_point(t, {.x = 3.0F, .y = 0.0F, .z = 0.0F}), 2.0, 0.0, 0.0, 1e-6);
    // Beside the long edge bc: its middle.
    check_vec(sim::closest_point(t, {.x = 2.0F, .y = 2.0F, .z = 0.0F}), 1.0, 1.0, 0.0, 1e-6);
    // Beyond corner c, along ac and off to one side of it: the corner.
    check_vec(sim::closest_point(t, {.x = 0.0F, .y = 3.0F, .z = 0.0F}), 0.0, 2.0, 0.0, 1e-6);
    check_vec(sim::closest_point(t, {.x = -1.0F, .y = 3.0F, .z = 1.0F}), 0.0, 2.0, 0.0, 1e-6);
    // Beside edge ac: onto the edge.
    check_vec(sim::closest_point(t, {.x = -1.0F, .y = 0.5F, .z = 0.0F}), 0.0, 0.5, 0.0, 1e-6);
}

TEST_CASE("world: a triangle with no area is the line or the point it is", "[world]") {
    // Two corners the same, all three the same, or all three in a line: a map made by a program
    // can have such triangles. The nearest point used to come out as "not a number".
    const fc::Vec3 o{.x = 1.0F, .y = 1.0F, .z = -1.0F};
    const fc::Vec3 e{.x = 3.0F, .y = 1.0F, .z = -1.0F};      // 2 m north of o
    const fc::Vec3 beside{.x = 2.0F, .y = 4.0F, .z = -1.0F}; // beside the middle of the line o-e
    const fc::Vec3 beyond{.x = 5.0F, .y = 2.0F, .z = -1.0F}; // past e
    // The same line, with the doubled corner in each place.
    const std::array<sim::Triangle, 3> lines{sim::Triangle{.a = o, .b = o, .c = e},
                                             sim::Triangle{.a = o, .b = e, .c = o},
                                             sim::Triangle{.a = e, .b = o, .c = o}};
    for (const sim::Triangle& line : lines) {
        check_vec(sim::closest_point(line, beside), 2.0, 1.0, -1.0, 1e-6);
        check_vec(sim::closest_point(line, beyond), 3.0, 1.0, -1.0, 1e-6);
    }
    // Three corners in a line, the middle one in each place: the line from end to end.
    const fc::Vec3 far_end{.x = 7.0F, .y = 1.0F, .z = -1.0F};
    const std::array<sim::Triangle, 3> in_a_line{sim::Triangle{.a = o, .b = e, .c = far_end},
                                                 sim::Triangle{.a = e, .b = o, .c = far_end},
                                                 sim::Triangle{.a = o, .b = far_end, .c = e}};
    for (const sim::Triangle& line : in_a_line) {
        check_vec(sim::closest_point(line, beside), 2.0, 1.0, -1.0, 1e-6);
        check_vec(sim::closest_point(line, beyond), 5.0, 1.0, -1.0, 1e-6);
        check_vec(sim::closest_point(line, {.x = 9.0F, .y = 0.0F, .z = 0.0F}), 7.0, 1.0, -1.0,
                  1e-6);
    }
    // A point.
    check_vec(sim::closest_point({.a = o, .b = o, .c = o}, beside), 1.0, 1.0, -1.0, 1e-6);
}

TEST_CASE("world: the floor is left out, every other surface kept", "[world]") {
    std::vector<sim::Triangle> map = wall_ahead();
    const fc::Vec3 a{.x = -50.0F, .y = -50.0F, .z = 0.0F};
    const fc::Vec3 b{.x = 50.0F, .y = -50.0F, .z = 0.0F};
    const fc::Vec3 c{.x = 50.0F, .y = 50.0F, .z = 0.0F};
    const fc::Vec3 d{.x = -50.0F, .y = 50.0F, .z = 0.0F};
    map.push_back({.a = a, .b = b, .c = c});
    map.push_back({.a = a, .b = c, .c = d});
    const sim::World world(map);
    // The wall's 12 triangles, less the two of its bottom face: that lies on the floor too.
    CHECK(world.size() == 10);
}

TEST_CASE("world: a triangle with no area is left out, and takes no contact away from the wall "
          "beside it",
          "[world]") {
    // The wall, and lying on its south face a triangle with two corners the same: the quad meets
    // both at once. The wall's contact used to be lost to the other's "not a number", and the
    // quad flew through.
    std::vector<sim::Triangle> triangles = wall_ahead();
    const fc::Vec3 low{.x = 10.0F, .y = -1.0F, .z = -1.0F};
    const fc::Vec3 high{.x = 10.0F, .y = 1.0F, .z = -3.0F};
    triangles.push_back({.a = low, .b = low, .c = high});
    triangles.push_back({.a = low, .b = high, .c = high});
    triangles.push_back({.a = high, .b = low, .c = high});
    triangles.push_back({.a = low, .b = low, .c = low});
    const sim::World world(triangles);
    CHECK(world.size() == sim::World(wall_ahead()).size()); // the wall's own, and no more

    const std::optional<sim::Contact> contact =
        world.deepest_contact({.x = 9.9F, .y = 0.0F, .z = -2.0F}, 0.15F);
    REQUIRE(contact);
    CHECK_THAT(contact->depth_m, WithinAbs(0.05, 1e-5));
    check_vec(contact->normal, -1.0, 0.0, 0.0, 1e-5);

    // Flown at it at 2 m/s for two seconds: it is stopped at the wall, and never gets past it.
    sim::QuadState s = flying({.x = 8.0F, .y = 0.0F, .z = -2.0F}, {.x = 2.0F});
    float furthest_north_m = s.position_m.x;
    const sim::QuadParams p;
    const std::array<float, 4> hover{sim::hover_thrust_n(p), sim::hover_thrust_n(p),
                                     sim::hover_thrust_n(p), sim::hover_thrust_n(p)};
    for (int i = 0; i < 2 * sim::kStepHz; ++i) {
        sim::step_body(s, p, hover, sim::kStepDt);
        sim::collide(s, p, world, sim::kStepDt);
        furthest_north_m = std::max(furthest_north_m, s.position_m.x);
    }
    CHECK(static_cast<double>(furthest_north_m) < 10.0 - kR + 0.01);
    CHECK(std::isfinite(s.position_m.x));
}

TEST_CASE("world: far from every surface there is no contact", "[world]") {
    const sim::World world(wall_ahead());
    CHECK_FALSE(world.deepest_contact({.x = 0.0F, .y = 0.0F, .z = -2.0F}, sim::kQuadRadiusM));
    CHECK_FALSE(world.deepest_contact({.x = 9.8F, .y = 0.0F, .z = -2.0F}, sim::kQuadRadiusM));
}

TEST_CASE("world: a sphere against a wall is pushed back the way it came, by its overlap",
          "[world]") {
    const sim::World world(wall_ahead());
    // Centre 0.1 m south of the wall: 0.05 m too close, and the way out is south.
    const std::optional<sim::Contact> c =
        world.deepest_contact({.x = 9.9F, .y = 0.0F, .z = -2.0F}, sim::kQuadRadiusM);
    REQUIRE(c);
    check_vec(c->normal, -1.0, 0.0, 0.0, 1e-5);
    CHECK_THAT(c->depth_m, WithinAbs(kR - 0.1, 1e-5));
}

TEST_CASE("world: a sphere centred on a surface is pushed out along the face", "[world]") {
    const sim::World world(wall_ahead());
    const std::optional<sim::Contact> c =
        world.deepest_contact({.x = 10.0F, .y = 1.0F, .z = -2.0F}, sim::kQuadRadiusM);
    REQUIRE(c);
    CHECK_THAT(std::fabs(c->normal.x), WithinAbs(1.0, 1e-5));
    CHECK_THAT(c->depth_m, WithinAbs(kR, 1e-5));
}

TEST_CASE("world: a long wall is found all along it, whichever grid cells it crosses", "[world]") {
    const float east = GENERATE(-39.0F, -0.5F, 0.0F, 17.3F, 39.0F);
    CAPTURE(east);
    const sim::World world(
        box({.x = 10.0F, .y = -40.0F, .z = -4.0F}, {.x = 10.2F, .y = 40.0F, .z = 0.0F}));
    const std::optional<sim::Contact> c =
        world.deepest_contact({.x = 9.9F, .y = east, .z = -2.0F}, sim::kQuadRadiusM);
    REQUIRE(c);
    CHECK_THAT(c->depth_m, WithinAbs(kR - 0.1, 1e-5));
}

// ---------------------------------------------------------------------------
// The quad against the map
// ---------------------------------------------------------------------------

// Catch2's checks count as branches for clang-tidy's complexity measure, and this test has many.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("world: flying gently into a wall bounces the quad back off it", "[world]") {
    // Hovering, 2 m/s north and 1 m/s east: drag has slowed it to about 1.7 m/s north when it
    // meets the wall, 0.46 s later. The wall pushes it out to half a millimetre short of just
    // touching and sends 30 % of that back. Friction can take 0.65 times that speed (half the push)
    // off its eastward speed: all of it here. Acting on its north side, friction yaws it
    // anticlockwise, as fast as a hit can. Then it drifts back south.
    const sim::World world(wall_ahead());
    const sim::QuadParams p;
    const float t = sim::hover_thrust_n(p);
    const std::array<float, 4> thrust{t, t, t, t};
    sim::QuadState s =
        flying({.x = 9.0F, .y = 0.0F, .z = -2.0F}, {.x = 2.0F, .y = 1.0F, .z = 0.0F});
    fc::Vec3 before{}; // as it meets the wall
    bool hard_hit = false;
    for (int i = 0; i < 1000 && s.velocity_mps.x > 0.0F; ++i) {
        sim::step_body(s, p, thrust, kDt);
        before = s.velocity_mps;
        hard_hit = sim::collide(s, p, world, kDt).has_value() || hard_hit;
    }
    REQUIRE(s.velocity_mps.x < 0.0F);
    CHECK_THAT(before.x, WithinAbs(1.7, 0.05));
    CHECK_FALSE(hard_hit); // not over 3 m/s
    CHECK_THAT(s.position_m.x, WithinAbs(10.0 - kR + kSlop, 1e-5));
    CHECK_THAT(s.velocity_mps.x, WithinAbs(-0.3 * static_cast<double>(before.x), 1e-5));
    CHECK_THAT(s.velocity_mps.y, WithinAbs(std::max(static_cast<double>(before.y) -
                                                        (0.65 * static_cast<double>(before.x)),
                                                    0.0),
                                           1e-5));
    CHECK_THAT(s.rate_rps.z, WithinAbs(-sim::kMaxHitSpinRps, 1e-5));
    CHECK(run(s, world, t, 0.5F).empty());
    CHECK(static_cast<double>(s.position_m.x) < 10.0 - kR - 0.1);
}

TEST_CASE("world: flying into a wall faster than 3 m/s would have crashed a real quad: it's "
          "reported, and the quad bounces back off it",
          "[world]") {
    // 6 m/s north, 2 m up, hovering. Drag, (0.2 v + 1/2 rho CdA v^2) / m, slows it to 5.3 m/s over
    // the 1.85 m to the wall. The wall sends 30 % of that back, with nothing to turn the quad, and
    // it drifts back south, still 2 m up.
    const sim::World world(wall_ahead());
    sim::QuadState s =
        flying({.x = 8.0F, .y = 0.0F, .z = -2.0F}, {.x = 6.0F, .y = 0.0F, .z = 0.0F});
    const std::vector<sim::HardHit> hits =
        run(s, world, sim::hover_thrust_n(sim::QuadParams{}), 1.0F);
    REQUIRE(hits.size() == 1);
    CHECK(hits[0].what == sim::HardHit::What::Surface);
    CHECK_THAT(hits[0].speed_mps, WithinAbs(5.3, 0.05));
    CHECK(hits[0].tilt_rad == 0.0F);
    CHECK(s.velocity_mps.x < -1.0F);
    CHECK(static_cast<double>(s.position_m.x) < 10.0 - kR - 0.5);
    CHECK_THAT(s.position_m.z, WithinAbs(-2.0, 1e-3));
    CHECK_FALSE(s.on_ground);
}

TEST_CASE("world: a quad dropped gently onto a roof sits on it, its accelerometer reading 1 g",
          "[world]") {
    // A roof slab whose top is 4.2 m up. Dropped from 0.35 m above touching it, the quad meets it
    // at sqrt(2 g 0.35) = 2.6 m/s: not a hard hit. It bounces up at 30 % of that, 0.78 m/s, then
    // at 0.23 m/s, too slowly to bounce again, and it sits there.
    const sim::World world(
        box({.x = -5.0F, .y = -5.0F, .z = -4.2F}, {.x = 5.0F, .y = 5.0F, .z = -4.0F}));
    sim::QuadState s = flying({.x = 0.0F, .y = 0.0F, .z = -4.7F}, {});
    CHECK(run(s, world, 0.0F, 2.0F).empty());
    CHECK_THAT(-s.position_m.z, WithinAbs(4.2 + kR, 1e-3));
    CHECK_THAT(s.velocity_mps.z, WithinAbs(0.0, 1e-3));
    check_vec(s.specific_force_mps2, 0.0, 0.0, -kG, 1e-3);
}

TEST_CASE("world: sitting on a roof the quad reads a steady 1 g, however high or far off the "
          "roof is",
          "[world]") {
    // At the simulator's own step, 125 us. A quad left exactly touching a roof isn't touching it
    // as far as the next step can tell, and it fell until its position could show the fall: 100 m
    // up that took 25 steps. Then it landed with 25 steps' worth of speed, which the
    // accelerometer read as a jolt of 25 g, over and over, where it should read 1 g all along.
    const float height_m = GENERATE(4.2F, 50.0F, 100.0F, 1000.0F);
    const float north_m = GENERATE(0.0F, 1000.0F);
    CAPTURE(height_m, north_m);
    const sim::World world(box({.x = north_m - 5.0F, .y = -5.0F, .z = -height_m},
                               {.x = north_m + 5.0F, .y = 5.0F, .z = 0.2F - height_m}));
    // Dropped from 5 cm above touching it, it lands at 1 m/s, bounces once and settles.
    sim::QuadState s =
        flying({.x = north_m, .y = 0.0F, .z = -(height_m + sim::kQuadRadiusM + 0.05F)}, {});
    const sim::QuadParams p;
    const std::array<float, 4> no_thrust{};
    for (int i = 0; i < sim::kStepHz; ++i) { // a second to settle
        sim::step_body(s, p, no_thrust, sim::kStepDt);
        sim::collide(s, p, world, sim::kStepDt);
    }
    double least_g = 1.0;
    double most_g = 1.0;
    double most_sideways_g = 0.0;
    for (int i = 0; i < sim::kStepHz; ++i) { // and a second sitting there
        sim::step_body(s, p, no_thrust, sim::kStepDt);
        sim::collide(s, p, world, sim::kStepDt);
        const double up_g = static_cast<double>(-s.specific_force_mps2.z) / kG;
        least_g = std::min(least_g, up_g);
        most_g = std::max(most_g, up_g);
        most_sideways_g = std::max(
            most_sideways_g,
            static_cast<double>(std::hypot(s.specific_force_mps2.x, s.specific_force_mps2.y)) / kG);
    }
    CHECK(least_g > 0.99);
    CHECK(most_g < 1.01);
    CHECK(most_sideways_g < 0.01);
    CHECK_THAT(static_cast<double>(-s.position_m.z),
               WithinAbs(static_cast<double>(height_m) + kR, 1e-3));
    CHECK_THAT(fc::length(s.velocity_mps), WithinAbs(0.0, 2e-3));
}

TEST_CASE("world: flown into a corner, both walls stop the quad in the same step", "[world]") {
    // Two walls meeting at a right angle: one faces south at 10 m north, the other faces west
    // at 3 m east. The quad is 1 cm into the first and 5 mm into the second, moving into both,
    // fast enough along the first that its friction can't stop the slide. One step's collisions
    // settle the two.
    std::vector<sim::Triangle> triangles =
        box({.x = 10.0F, .y = -5.0F, .z = -4.0F}, {.x = 10.2F, .y = 5.0F, .z = 0.0F});
    const std::vector<sim::Triangle> east_wall =
        box({.x = 0.0F, .y = 3.0F, .z = -4.0F}, {.x = 10.0F, .y = 3.2F, .z = 0.0F});
    triangles.insert(triangles.end(), east_wall.begin(), east_wall.end());
    const sim::World world(triangles);
    const float radius = sim::kQuadRadiusM;
    sim::QuadState s =
        flying({.x = 10.0F - radius + 0.01F, .y = 3.0F - radius + 0.005F, .z = -2.0F},
               {.x = 0.6F, .y = 2.0F, .z = 0.0F});
    sim::collide(s, sim::QuadParams{}, world, sim::kStepDt);
    // Bounced off the second, and no longer moving into the first: the second's friction took
    // the little speed its bounce off the first had left it.
    CHECK(s.velocity_mps.x <= 0.0F);
    CHECK(s.velocity_mps.y < 0.0F);
    // Out of both, to within a millimetre.
    CHECK(static_cast<double>(s.position_m.x) < 10.0 - kR + 1e-3);
    CHECK(static_cast<double>(s.position_m.y) < 3.0 - kR + 1e-3);
}

TEST_CASE("world: a quad dropped onto a roof from 2 m would have crashed a real quad: it's "
          "reported, and the quad bounces and sits on the roof",
          "[world]") {
    // Falling 1.85 m against the drag of its top, k = 1/2 rho CdA / m, it meets the roof at
    // sqrt(g / k (1 - exp(-2 k 1.85))) = 5.94 m/s. A map's roof is a surface like any other. The
    // quad bounces up at 1.8 m/s, then at 0.53 and 0.16 m/s, too slowly to bounce again, and sits
    // on the roof, not on the ground below.
    const sim::World world(
        box({.x = -5.0F, .y = -5.0F, .z = -4.2F}, {.x = 5.0F, .y = 5.0F, .z = -4.0F}));
    sim::QuadState s = flying({.x = 0.0F, .y = 0.0F, .z = -6.2F}, {});
    const std::vector<sim::HardHit> hits = run(s, world, 0.0F, 2.0F);
    REQUIRE(hits.size() == 1);
    CHECK(hits[0].what == sim::HardHit::What::Surface);
    CHECK_THAT(hits[0].speed_mps, WithinAbs(5.94, 0.02));
    CHECK_FALSE(s.on_ground);
    CHECK_THAT(-s.position_m.z, WithinAbs(4.2 + kR, 1e-3));
    CHECK_THAT(s.velocity_mps.z, WithinAbs(0.0, 1e-3));
    check_vec(s.specific_force_mps2, 0.0, 0.0, -kG, 1e-3);
}

TEST_CASE("world: in the simulation the map bounces a quad back, and reports a hit that would "
          "have crashed a real quad",
          "[world]") {
    // A pillar 1.5 m north of the take-off point, the quad hovering level in angle mode 3 m up and
    // drifting towards it. Drag slows the slow one to about 1 m/s by the time it gets there, about
    // 1 s later, and the pillar sends it back at 0.3 m/s. The fast one gets there at over 5 m/s,
    // a hard hit, and the pillar sends it back at 30 % of that. Either flies on.
    const auto [speed_mps, hard] = GENERATE(table<float, bool>({{1.5F, false}, {6.0F, true}}));
    CAPTURE(speed_mps);
    const sim::World world(
        box({.x = 1.5F, .y = -0.25F, .z = -6.0F}, {.x = 2.0F, .y = 0.25F, .z = 0.0F}));
    sim::SimState s;
    s.surfaces = &world;
    const fc::RcInput rc = flight_test::take_off(s, fc::Mode::Angle, 3.0F);
    s.quad.state().position_m.x = 0.0F;
    s.quad.state().velocity_mps = {.x = speed_mps, .y = 0.0F, .z = 0.0F};
    const std::vector<sim::HardHit> hits = flight_test::run(s, rc, 2.0F);
    CHECK(hits.size() == (hard ? 1U : 0U));
    if (hard && !hits.empty()) {
        CHECK(hits[0].what == sim::HardHit::What::Surface);
        CHECK(hits[0].speed_mps > 5.0F);
    }
    CHECK(s.quad.state().position_m.x < 1.5F - sim::kQuadRadiusM - 0.1F);
    CHECK(s.quad.state().velocity_mps.x < -0.1F);
    CHECK(s.quad.state().position_m.z < -2.0F); // still flying
}

// ---------------------------------------------------------------------------
// The map's edges
// ---------------------------------------------------------------------------

TEST_CASE("world: a quad is within the map's bounds at any height, and out past any edge",
          "[world]") {
    const sim::Bounds b{
        .north_min_m = -100.0F, .north_max_m = 100.0F, .east_min_m = -50.0F, .east_max_m = 80.0F};
    CHECK(sim::within(b, {}));
    CHECK(sim::within(b, {.x = 99.9F, .y = 79.9F, .z = -500.0F}));
    CHECK(sim::within(b, {.x = -100.0F, .y = -50.0F, .z = 0.0F})); // on the corners
    CHECK(sim::within(b, {.x = 100.0F, .y = 80.0F, .z = 0.0F}));
    CHECK_FALSE(sim::within(b, {.x = 100.1F, .y = 0.0F, .z = -2.0F}));
    CHECK_FALSE(sim::within(b, {.x = -100.1F, .y = 0.0F, .z = -2.0F}));
    CHECK_FALSE(sim::within(b, {.x = 0.0F, .y = 80.1F, .z = -2.0F}));
    CHECK_FALSE(sim::within(b, {.x = 0.0F, .y = -50.1F, .z = -2.0F}));
}

TEST_CASE("world: a map's bounds are the extent of all its corners, the floor included",
          "[world]") {
    CHECK(sim::bounds_of({}).north_max_m == 0.0F);
    std::vector<sim::Triangle> map =
        box({.x = 10.0F, .y = -5.0F, .z = -4.0F}, {.x = 10.2F, .y = 5.0F, .z = 0.0F});
    // A floor, lying flat at ground level: World leaves it out, but it sets the edges.
    map.push_back({.a = {.x = -50.0F, .y = -30.0F, .z = 0.0F},
                   .b = {.x = 60.0F, .y = -30.0F, .z = 0.0F},
                   .c = {.x = 60.0F, .y = 40.0F, .z = 0.0F}});
    const sim::Bounds b = sim::bounds_of(map);
    CHECK(b.north_min_m == -50.0F);
    CHECK(b.north_max_m == 60.0F);
    CHECK(b.east_min_m == -30.0F);
    CHECK(b.east_max_m == 40.0F);
}
