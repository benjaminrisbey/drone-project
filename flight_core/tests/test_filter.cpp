#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <fc/filter.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

using Catch::Matchers::WithinAbs;

// The PT1 rule from filter.hpp: out += k (in - out), k = 1 - e^(-dt / RC), RC = 1 / (2 pi cutoff).
// Expected values come from that rule and from the continuous filter it copies: a step reaches
// 1 - e^(-t / RC); a sine at the cut-off comes out at 1/sqrt 2.

namespace {

constexpr float kDt = 0.001F;

// Feeds a unit-amplitude sine of `hz` through a fresh filter, long enough to settle, and returns
// the output's amplitude over the last two seconds.
float sine_gain(float cutoff_hz, float hz) {
    fc::Pt1Filter f(cutoff_hz, kDt);
    float peak = 0.0F;
    for (int i = 0; i < 5000; ++i) {
        const float t = static_cast<float>(i) * kDt;
        const float out = f.apply(std::sin(2.0F * std::numbers::pi_v<float> * hz * t));
        if (i >= 3000) {
            peak = std::max(peak, std::fabs(out));
        }
    }
    return peak;
}

} // namespace

TEST_CASE("pt1 filter passes its input straight through until given a cut-off", "[filter]") {
    fc::Pt1Filter f;
    CHECK(f.apply(3.0F) == 3.0F);
    CHECK(f.apply(-7.5F) == -7.5F);
}

TEST_CASE("pt1 filter with a cut-off of zero or less doesn't filter", "[filter]") {
    const float cutoff = GENERATE(0.0F, -10.0F);
    fc::Pt1Filter f(cutoff, kDt);
    CHECK(f.gain() == 1.0F);
    CHECK(f.apply(2.0F) == 2.0F);
}

TEST_CASE("pt1 filter gain is 1 - e^(-dt / RC) with RC = 1 / (2 pi cutoff)", "[filter]") {
    const fc::Pt1Filter f(100.0F, kDt);
    const double rc = 1.0 / (2.0 * std::numbers::pi * 100.0);
    CHECK_THAT(f.gain(), WithinAbs(1.0 - std::exp(-0.001 / rc), 1e-6));
}

TEST_CASE("pt1 filter steps towards its input by the gain each sample", "[filter]") {
    fc::Pt1Filter f(20.0F, kDt);
    const auto k = static_cast<double>(f.gain());
    CHECK_THAT(f.apply(1.0F), WithinAbs(k, 1e-6));
    CHECK_THAT(f.apply(1.0F), WithinAbs(k + (k * (1.0 - k)), 1e-6));
    float out = 0.0F;
    for (int i = 0; i < 8; ++i) {
        out = f.apply(1.0F);
    }
    CHECK_THAT(out, WithinAbs(1.0 - std::pow(1.0 - k, 10.0), 1e-5)); // 10 samples in all
}

TEST_CASE("pt1 filter step response reaches 63 % after one time constant", "[filter]") {
    // A cut-off of 1 / (2 pi 0.02) Hz gives RC = 20 ms: 20 samples.
    fc::Pt1Filter f(static_cast<float>(1.0 / (2.0 * std::numbers::pi * 0.02)), kDt);
    float out = 0.0F;
    for (int i = 0; i < 20; ++i) {
        out = f.apply(1.0F);
    }
    CHECK_THAT(out, WithinAbs(1.0 - std::exp(-1.0), 1e-4));
}

TEST_CASE("pt1 filter settles on a constant input", "[filter]") {
    fc::Pt1Filter f(30.0F, kDt);
    float out = 0.0F;
    for (int i = 0; i < 2000; ++i) {
        out = f.apply(4.2F);
    }
    CHECK_THAT(out, WithinAbs(4.2, 1e-4));
}

TEST_CASE("pt1 filter brings a sine at the cut-off down to 1/sqrt 2", "[filter]") {
    CHECK_THAT(sine_gain(20.0F, 20.0F), WithinAbs(1.0 / std::sqrt(2.0), 0.02));
}

TEST_CASE("pt1 filter lets a sine well below the cut-off through", "[filter]") {
    CHECK(sine_gain(80.0F, 5.0F) > 0.99F);
}

TEST_CASE("pt1 filter cuts a sine ten times the cut-off to about a tenth", "[filter]") {
    // First order: 1 / sqrt(1 + 10^2) = 0.0995 for the continuous filter.
    CHECK_THAT(sine_gain(20.0F, 200.0F), WithinAbs(1.0 / std::sqrt(101.0), 0.02));
}

TEST_CASE("pt1 filter reset sets the output the next sample starts from", "[filter]") {
    fc::Pt1Filter f(10.0F, kDt);
    f.reset(5.0F);
    CHECK(f.value() == 5.0F);
    CHECK_THAT(f.apply(5.0F), WithinAbs(5.0, 1e-6));
    f.reset();
    CHECK(f.value() == 0.0F);
}

TEST_CASE("pt1 filter configure changes the cut-off but keeps the output", "[filter]") {
    fc::Pt1Filter f(10.0F, kDt);
    f.reset(2.0F);
    f.configure(50.0F, kDt);
    CHECK(f.value() == 2.0F);
    CHECK_THAT(f.gain(), WithinAbs(1.0 - std::exp(-0.001 * 2.0 * std::numbers::pi * 50.0), 1e-6));
}

TEST_CASE("pt1 filter for three axes filters each one on its own", "[filter]") {
    fc::Pt1Filter3 f(20.0F, kDt);
    const fc::Pt1Filter single(20.0F, kDt);
    const auto k = static_cast<double>(single.gain());
    const fc::Vec3 out = f.apply({.x = 1.0F, .y = -2.0F, .z = 0.0F});
    CHECK_THAT(out.x, WithinAbs(k, 1e-6));
    CHECK_THAT(out.y, WithinAbs(-2.0 * k, 1e-6));
    CHECK(out.z == 0.0F);
    f.reset({.x = 3.0F, .y = 0.0F, .z = 1.0F});
    CHECK(f.value().x == 3.0F);
    CHECK(f.value().z == 1.0F);
}

// ---------------------------------------------------------------------------
// PT2: two PT1 filters in a row
// ---------------------------------------------------------------------------

namespace {

// As sine_gain, through a PT2's x axis.
float pt2_sine_gain(float cutoff_hz, float hz) {
    fc::Pt2Filter3 f(cutoff_hz, kDt);
    float peak = 0.0F;
    for (int i = 0; i < 5000; ++i) {
        const float t = static_cast<float>(i) * kDt;
        const fc::Vec3 out = f.apply(
            {.x = std::sin(2.0F * std::numbers::pi_v<float> * hz * t), .y = 0.0F, .z = 0.0F});
        if (i >= 3000) {
            peak = std::max(peak, std::fabs(out.x));
        }
    }
    return peak;
}

} // namespace

TEST_CASE("pt2 filter passes its input straight through until given a cut-off", "[filter]") {
    fc::Pt2Filter3 f;
    const fc::Vec3 out = f.apply({.x = 3.0F, .y = -7.5F, .z = 0.25F});
    CHECK(out.x == 3.0F);
    CHECK(out.y == -7.5F);
    CHECK(out.z == 0.25F);
    fc::Pt2Filter3 off(0.0F, kDt);
    CHECK(off.apply({.x = 2.0F, .y = 0.0F, .z = 0.0F}).x == 2.0F);
}

TEST_CASE("pt2 filter brings a sine at the cut-off down to 1/sqrt 2", "[filter]") {
    // The pair together, not each of the two: that is what the cut-off's correction is for.
    CHECK_THAT(pt2_sine_gain(20.0F, 20.0F), WithinAbs(1.0 / std::sqrt(2.0), 0.02));
}

TEST_CASE("pt2 filter lets a sine well below the cut-off through", "[filter]") {
    CHECK(pt2_sine_gain(80.0F, 5.0F) > 0.99F);
}

TEST_CASE("pt2 filter cuts a sine ten times the cut-off to about a fortieth", "[filter]") {
    // Each of the two is a PT1 at 1.554 times the cut-off, so 6.44 times its own:
    // 1 / (1 + 6.44^2) = 0.0236 for the continuous pair. A PT1 leaves a tenth.
    const double continuous = 1.0 / (1.0 + ((10.0 / 1.553774) * (10.0 / 1.553774)));
    CHECK_THAT(pt2_sine_gain(20.0F, 200.0F), WithinAbs(continuous, 0.01));
    CHECK(pt2_sine_gain(20.0F, 200.0F) < 0.5F * sine_gain(20.0F, 200.0F));
}

TEST_CASE("pt2 filter settles on a constant input, each axis on its own", "[filter]") {
    fc::Pt2Filter3 f(25.0F, kDt);
    fc::Vec3 out;
    for (int i = 0; i < 1000; ++i) {
        out = f.apply({.x = 1.0F, .y = -2.0F, .z = 0.0F});
    }
    CHECK_THAT(out.x, WithinAbs(1.0, 1e-4));
    CHECK_THAT(out.y, WithinAbs(-2.0, 1e-4));
    CHECK(out.z == 0.0F);
}

TEST_CASE("pt2 filter reset sets both of the two, so the output stays where it is put",
          "[filter]") {
    fc::Pt2Filter3 f(25.0F, kDt);
    f.reset({.x = 5.0F, .y = -1.0F, .z = 0.5F});
    CHECK(f.value().x == 5.0F);
    // Fed the same value, it doesn't move: with only the second of the two set, it would sag
    // towards the first.
    const fc::Vec3 out = f.apply({.x = 5.0F, .y = -1.0F, .z = 0.5F});
    CHECK_THAT(out.x, WithinAbs(5.0, 1e-6));
    CHECK_THAT(out.y, WithinAbs(-1.0, 1e-6));
    CHECK_THAT(out.z, WithinAbs(0.5, 1e-6));
}

TEST_CASE("pt2 filter configure changes the cut-off but keeps the output", "[filter]") {
    fc::Pt2Filter3 f(10.0F, kDt);
    f.reset({.x = 2.0F, .y = 0.0F, .z = 0.0F});
    f.configure(50.0F, kDt);
    CHECK(f.value().x == 2.0F);
}

// ---------------------------------------------------------------------------
// Three in a row: PT3
// ---------------------------------------------------------------------------

namespace {

// How much of a sine at `hz` comes through a PT3 with the cut-off `cutoff_hz`: the biggest
// output over the second of the two seconds it is fed.
double pt3_gain_at(float hz, float cutoff_hz) {
    fc::Pt3Filter f(cutoff_hz, kDt);
    double biggest = 0.0;
    const int steps = static_cast<int>(std::lround(2.0F / kDt));
    for (int i = 0; i < steps; ++i) {
        const float t = static_cast<float>(i) * kDt;
        const float out = f.apply(std::sin(2.0F * std::numbers::pi_v<float> * hz * t));
        if (i >= steps / 2) {
            biggest = std::max(biggest, static_cast<double>(std::fabs(out)));
        }
    }
    return biggest;
}

} // namespace

TEST_CASE("pt3 filter with no cut-off passes its input straight through", "[filter]") {
    fc::Pt3Filter f;
    CHECK(f.apply(3.5F) == 3.5F);
    fc::Pt3Filter off(0.0F, kDt);
    CHECK(off.apply(-2.0F) == -2.0F);
}

TEST_CASE("pt3 filter is 3 dB down at its cut-off, and far steeper past it than a pt1",
          "[filter]") {
    // The three together, not each of them, are at 1 / sqrt 2 at the cut-off.
    CHECK_THAT(pt3_gain_at(20.0F, 20.0F), WithinAbs(1.0 / std::numbers::sqrt2, 0.02));
    // Well below it, nearly everything comes through.
    CHECK(pt3_gain_at(2.0F, 20.0F) > 0.98);
    // At five times the cut-off each stage's own cut-off (1.96 times it) is 2.55 times below:
    // each leaves 1 / sqrt(1 + 2.55^2) = 0.365, so the three leave 0.049. A PT1 leaves 0.196.
    CHECK_THAT(pt3_gain_at(100.0F, 20.0F), WithinAbs(0.049, 0.01));
}

TEST_CASE("pt3 filter answers a step with no corner at the start and no overshoot", "[filter]") {
    fc::Pt3Filter f(30.0F, kDt);
    float last = 0.0F;
    float first_move = 0.0F;
    float biggest_move = 0.0F;
    for (int i = 0; i < 200; ++i) {
        const float out = f.apply(1.0F);
        if (i == 0) {
            first_move = out;
        }
        biggest_move = std::max(biggest_move, out - last);
        CHECK(out >= last); // never back down
        CHECK(out <= 1.0F); // never past the input
        last = out;
    }
    // A PT1's biggest move is its first. This one starts gently: its first is each stage's
    // gain cubed (0.31 here, so 0.03), under a third of its biggest.
    CHECK(first_move < 0.33F * biggest_move);
    CHECK_THAT(last, WithinAbs(1.0, 1e-3));
}

TEST_CASE("pt3 filter reset sets all three stages, and configure keeps the output", "[filter]") {
    fc::Pt3Filter f(25.0F, kDt);
    f.reset(4.0F);
    CHECK(f.value() == 4.0F);
    CHECK_THAT(f.apply(4.0F), WithinAbs(4.0, 1e-6)); // with a stage left at 0 it would sag
    f.configure(80.0F, kDt);
    CHECK(f.value() == f.apply(f.value()));
}
