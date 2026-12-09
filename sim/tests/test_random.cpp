#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <sim/random.hpp>

#include <cmath>
#include <cstdint>

using Catch::Matchers::WithinAbs;

// The simulation's own random numbers, PCG32 plus Box-Muller (random.hpp).

TEST_CASE("random numbers match PCG32's published reference output", "[random]") {
    // The PCG reference implementation's demo, seeded with initstate 42 and initseq 54, prints
    // these first six numbers.
    sim::Random r(42, 54);
    CHECK(r.next_u32() == 0xa15c02b7U);
    CHECK(r.next_u32() == 0x7b47f409U);
    CHECK(r.next_u32() == 0xba1d3330U);
    CHECK(r.next_u32() == 0x83d2f293U);
    CHECK(r.next_u32() == 0xbfa4784bU);
    CHECK(r.next_u32() == 0xcbed606eU);
}

TEST_CASE("random numbers repeat for the same seed and differ for another", "[random]") {
    sim::Random a(7);
    sim::Random b(7);
    sim::Random c(8);
    bool any_different = false;
    for (int i = 0; i < 100; ++i) {
        const std::uint32_t x = a.next_u32();
        CHECK(x == b.next_u32());
        any_different = any_different || (x != c.next_u32());
    }
    CHECK(any_different);
}

TEST_CASE("random uniform samples stay in [0, 1) and average a half", "[random]") {
    sim::Random r(3);
    double sum = 0.0;
    const int n = 100000;
    for (int i = 0; i < n; ++i) {
        const float u = r.uniform();
        REQUIRE(u >= 0.0F);
        REQUIRE(u < 1.0F);
        sum += static_cast<double>(u);
    }
    CHECK_THAT(sum / n, WithinAbs(0.5, 0.005));
}

TEST_CASE("random uniform samples in a range stay in it", "[random]") {
    sim::Random r(4);
    for (int i = 0; i < 10000; ++i) {
        const float u = r.uniform(-1.5F, 1.5F);
        REQUIRE(u >= -1.5F);
        REQUIRE(u < 1.5F);
    }
}

TEST_CASE("random gaussian samples are independent of the one before", "[random]") {
    // Box-Muller makes samples in pairs: each must be unrelated to the one before, within a pair
    // or across two.
    sim::Random r(6);
    double previous = static_cast<double>(r.gaussian());
    double products = 0.0;
    double squares = 0.0;
    const int n = 100000;
    for (int i = 0; i < n; ++i) {
        const auto g = static_cast<double>(r.gaussian());
        products += g * previous;
        squares += g * g;
        previous = g;
    }
    CHECK_THAT(products / squares, WithinAbs(0.0, 0.02)); // the lag-1 correlation
}

TEST_CASE("random gaussian samples have mean 0 and standard deviation 1", "[random]") {
    sim::Random r(5);
    double sum = 0.0;
    double squares = 0.0;
    int beyond_two = 0;
    const int n = 200000;
    for (int i = 0; i < n; ++i) {
        const auto g = static_cast<double>(r.gaussian());
        REQUIRE(std::isfinite(g));
        sum += g;
        squares += g * g;
        beyond_two += std::fabs(g) > 2.0 ? 1 : 0;
    }
    const double mean = sum / n;
    CHECK_THAT(mean, WithinAbs(0.0, 0.01));
    CHECK_THAT(std::sqrt((squares / n) - (mean * mean)), WithinAbs(1.0, 0.01));
    // A normal distribution has 4.55 % of its samples more than two deviations out.
    CHECK_THAT(static_cast<double>(beyond_two) / n, WithinAbs(0.0455, 0.003));
}
