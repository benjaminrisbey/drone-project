#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/filter.hpp>
#include <fc/pid.hpp>

using Catch::Matchers::WithinAbs;

// Roadmap A1.7: the low-pass filter on the PID's D term (PidGains::d_cutoff_hz). The D term
// differentiates the measurement, which magnifies noise; the filter takes the edge off it.

namespace {

constexpr float kDt = 0.001F;

fc::PidGains d_only(float kd, float cutoff_hz) {
    return {.kd = kd, .d_cutoff_hz = cutoff_hz};
}

} // namespace

TEST_CASE("pid D filter turns a one-step spike into a small first-order response",
          "[pid d filter]") {
    fc::Pid pid(d_only(0.01F, 30.0F));
    pid.update(0.0F, 0.0F, kDt);
    // Unfiltered, a rise of 1 in 1 ms would give D = -10; filtered, -10 times the filter's gain.
    const auto k = static_cast<double>(fc::Pt1Filter(30.0F, kDt).gain());
    CHECK_THAT(pid.update(0.0F, 1.0F, kDt), WithinAbs(-10.0 * k, 1e-4));
}

TEST_CASE("pid D filter with a cut-off of 0 leaves D as it was", "[pid d filter]") {
    fc::Pid pid(d_only(0.01F, 0.0F));
    pid.update(0.0F, 0.0F, kDt);
    CHECK_THAT(pid.update(0.0F, 1.0F, kDt), WithinAbs(-10.0, 1e-3));
}

TEST_CASE("pid D filter still gives the full D for a steady slope", "[pid d filter]") {
    // The measurement rising steadily at 100 per second: D settles at -kd x 100.
    fc::Pid pid(d_only(0.01F, 30.0F));
    float out = 0.0F;
    for (int i = 0; i < 1000; ++i) {
        out = pid.update(0.0F, static_cast<float>(i) * 0.1F, kDt);
    }
    CHECK_THAT(out, WithinAbs(-1.0, 1e-3));
}

TEST_CASE("pid D filter is cleared by reset", "[pid d filter]") {
    fc::Pid pid(d_only(0.01F, 5.0F));
    for (int i = 0; i < 100; ++i) {
        pid.update(0.0F, static_cast<float>(i), kDt); // D builds up towards -10
    }
    pid.reset();
    pid.update(0.0F, 50.0F, kDt);
    // The first update after reset has no D, and the next starts from a filter at rest.
    const auto k = static_cast<double>(fc::Pt1Filter(5.0F, kDt).gain());
    CHECK_THAT(pid.update(0.0F, 50.0F, kDt), WithinAbs(0.0, 1e-6));
    CHECK_THAT(pid.update(0.0F, 51.0F, kDt), WithinAbs(-10.0 * k, 1e-4));
}

TEST_CASE("pid D filter follows a cut-off changed with set_gains", "[pid d filter]") {
    fc::Pid pid(d_only(0.01F, 0.0F));
    pid.update(0.0F, 0.0F, kDt);
    pid.update(0.0F, 0.0F, kDt); // the D filter is now in use, with no cut-off
    pid.set_gains(d_only(0.01F, 30.0F));
    const auto k = static_cast<double>(fc::Pt1Filter(30.0F, kDt).gain());
    CHECK_THAT(pid.update(0.0F, 1.0F, kDt), WithinAbs(-10.0 * k, 1e-4));
}
