#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/vec3.hpp>

#include <sim/imu_model.hpp>
#include <sim/quad.hpp>

#include <cmath>
#include <numbers>

using Catch::Matchers::WithinAbs;

// Expected values come from the model in imu_model.hpp (16-bit readings of +-2000 dps and +-16 g)
// and from what a real accelerometer reads: 1 g up at rest, nothing in free fall.

namespace {

constexpr float kDt = 0.001F;

struct Stats {
    fc::Vec3 mean;
    double stddev_x{};
};

// The mean of n gyro samples of a still quad, and their spread on x.
Stats gyro_stats(sim::ImuModel& imu, int n, float vibration) {
    const sim::QuadState still;
    fc::Vec3 sum{};
    double squares = 0.0;
    for (int i = 0; i < n; ++i) {
        const fc::Vec3 g = imu.sample(still, 0, kDt, vibration).gyro_dps;
        sum += g;
        squares += static_cast<double>(g.x) * static_cast<double>(g.x);
    }
    const fc::Vec3 mean = sum / static_cast<float>(n);
    const auto mean_x = static_cast<double>(mean.x);
    return {.mean = mean, .stddev_x = std::sqrt((squares / n) - (mean_x * mean_x))};
}

sim::ImuModel perfect() {
    sim::ImuModel imu;
    imu.set_noise_enabled(false);
    return imu;
}

} // namespace

TEST_CASE("imu with noise off reads the true rate in dps and the specific force in g", "[imu]") {
    sim::ImuModel imu = perfect();
    sim::QuadState s;
    s.rate_rps = {.x = 1.0F, .y = -0.5F, .z = 0.25F};
    const fc::ImuSample out = imu.sample(s, 1234, kDt, 0.0F);
    CHECK_THAT(out.gyro_dps.x, WithinAbs(180.0 / std::numbers::pi, 1e-4));
    CHECK_THAT(out.gyro_dps.y, WithinAbs(-90.0 / std::numbers::pi, 1e-4));
    CHECK_THAT(out.gyro_dps.z, WithinAbs(45.0 / std::numbers::pi, 1e-4));
    CHECK(out.t_us == 1234U);
}

TEST_CASE("imu accelerometer reads 1 g up at rest and nothing in free fall", "[imu]") {
    sim::ImuModel imu = perfect();
    const sim::QuadState rest; // on the ground
    CHECK_THAT(imu.sample(rest, 0, kDt, 0.0F).accel_g.z, WithinAbs(-1.0, 1e-6));
    sim::QuadState falling;
    falling.specific_force_mps2 = {};
    CHECK_THAT(fc::length(imu.sample(falling, 0, kDt, 0.0F).accel_g), WithinAbs(0.0, 1e-6));
}

TEST_CASE("imu accelerometer of a quad still at 30 degrees of roll reads gravity tilted", "[imu]") {
    // Rolled right, "up" leans towards the body's left: (0, -sin 30, -cos 30) g.
    sim::ImuModel imu = perfect();
    sim::QuadState s;
    s.attitude =
        fc::from_euler({.roll_rad = fc::deg_to_rad(30.0F), .pitch_rad = 0.0F, .yaw_rad = 0.0F});
    s.specific_force_mps2 =
        fc::rotate_inverse(s.attitude, {.x = 0.0F, .y = 0.0F, .z = -sim::kStandardGravity});
    const fc::Vec3 a = imu.sample(s, 0, kDt, 0.0F).accel_g;
    CHECK_THAT(a.x, WithinAbs(0.0, 1e-6));
    CHECK_THAT(a.y, WithinAbs(-0.5, 1e-5));
    CHECK_THAT(a.z, WithinAbs(-std::sqrt(3.0) / 2.0, 1e-5));
}

TEST_CASE("imu gyro starts with a bias of up to the configured size on each axis", "[imu]") {
    sim::ImuNoise noise;
    noise.gyro_initial_bias_dps = 1.5F;
    const sim::ImuModel imu(noise, 42);
    const fc::Vec3 b = imu.gyro_bias_dps();
    CHECK(std::fabs(b.x) <= 1.5F);
    CHECK(std::fabs(b.y) <= 1.5F);
    CHECK(std::fabs(b.z) <= 1.5F);
    CHECK(fc::length(b) > 0.0F);
}

TEST_CASE("imu gyro on a still quad averages to its bias", "[imu]") {
    sim::ImuModel imu(sim::ImuNoise{}, 5);
    const fc::Vec3 bias = imu.gyro_bias_dps();
    const Stats st = gyro_stats(imu, 5000, 0.0F);
    CHECK_THAT(st.mean.x, WithinAbs(static_cast<double>(bias.x), 0.01));
    CHECK_THAT(st.mean.y, WithinAbs(static_cast<double>(bias.y), 0.01));
    CHECK_THAT(st.mean.z, WithinAbs(static_cast<double>(bias.z), 0.01));
}

TEST_CASE("imu gyro noise grows with the props' vibration", "[imu]") {
    const sim::ImuNoise noise;
    sim::ImuModel imu(noise, 9);
    const double quiet = gyro_stats(imu, 20000, 0.0F).stddev_x;
    const double loud = gyro_stats(imu, 20000, 1.0F).stddev_x;
    // Quiet, rounding to the 0.061 dps resolution adds about 0.018 dps on top of the 0.05 floor.
    CHECK_THAT(quiet, WithinAbs(std::hypot(0.05, 2000.0 / 32768.0 / std::sqrt(12.0)), 0.005));
    CHECK_THAT(loud, WithinAbs(0.05 + 5.0, 0.1));
}

TEST_CASE("imu readings are whole steps of the sensor's resolution", "[imu]") {
    sim::ImuModel imu(sim::ImuNoise{}, 11);
    sim::QuadState s;
    s.rate_rps = {.x = 0.3F, .y = -0.2F, .z = 0.1F};
    for (int i = 0; i < 100; ++i) {
        const fc::ImuSample out = imu.sample(s, 0, kDt, 0.5F);
        const double steps = static_cast<double>(out.gyro_dps.x) / (2000.0 / 32768.0);
        CHECK_THAT(steps, WithinAbs(std::round(steps), 1e-3));
        const double accel_steps = static_cast<double>(out.accel_g.z) / (16.0 / 32768.0);
        CHECK_THAT(accel_steps, WithinAbs(std::round(accel_steps), 1e-3));
    }
}

TEST_CASE("imu readings are clipped to the sensor's range", "[imu]") {
    sim::ImuModel imu(sim::ImuNoise{}, 12);
    sim::QuadState s;
    s.rate_rps = {.x = fc::deg_to_rad(3000.0F), .y = 0.0F, .z = 0.0F};
    s.specific_force_mps2 = {.x = 0.0F, .y = 0.0F, .z = -20.0F * sim::kStandardGravity};
    const fc::ImuSample out = imu.sample(s, 0, kDt, 0.0F);
    CHECK(out.gyro_dps.x == 2000.0F);
    CHECK(out.accel_g.z == -16.0F);
}

TEST_CASE("imu with the same seed gives the same readings", "[imu]") {
    sim::ImuModel a(sim::ImuNoise{}, 77);
    sim::ImuModel b(sim::ImuNoise{}, 77);
    const sim::QuadState s;
    for (int i = 0; i < 10; ++i) {
        CHECK(a.sample(s, 0, kDt, 0.5F).gyro_dps.x == b.sample(s, 0, kDt, 0.5F).gyro_dps.x);
    }
}

TEST_CASE("imu gyro bias wanders slowly", "[imu]") {
    sim::ImuNoise noise;
    noise.gyro_bias_walk_dps_per_rts = 0.1F;
    sim::ImuModel imu(noise, 3);
    const fc::Vec3 start = imu.gyro_bias_dps();
    const sim::QuadState s;
    for (int i = 0; i < 10000; ++i) {
        imu.sample(s, 0, kDt, 0.0F);
    }
    const float moved = fc::length(imu.gyro_bias_dps() - start);
    // A random walk of 0.1 dps per root second moves about 0.1 x sqrt(10 s) x sqrt(3 axes) = 0.55.
    CHECK(moved > 0.05F);
    CHECK(moved < 2.0F);
}
