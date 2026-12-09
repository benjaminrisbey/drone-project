#pragma once

// Our own random numbers: PCG32 (O'Neill, 2014) for the bits, and the Box-Muller transform for
// Gaussian samples. The standard library's distributions turn the same seed into different numbers
// on GCC and MSVC, and the tests must behave the same on CI's Linux and Windows jobs.

#include <cstdint>

namespace sim {

class Random {
public:
    // `seed` picks the starting point and `stream` one of 2^63 independent sequences (PCG's
    // initstate and initseq).
    explicit Random(std::uint64_t seed = 1, std::uint64_t stream = 1) noexcept;

    // The next 32 random bits.
    std::uint32_t next_u32() noexcept;

    // Uniform in [0, 1).
    float uniform() noexcept;

    // Uniform in [low, high).
    float uniform(float low, float high) noexcept;

    // Gaussian: mean 0, standard deviation 1.
    float gaussian() noexcept;

private:
    std::uint64_t state_{};
    std::uint64_t increment_{};
    float spare_{};
    bool has_spare_{};
};

} // namespace sim
