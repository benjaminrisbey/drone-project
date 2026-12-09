#include "sim/random.hpp"

#include <cmath>
#include <numbers>

namespace sim {

Random::Random(std::uint64_t seed, std::uint64_t stream) noexcept
    : increment_((stream << 1U) | 1U) { // the increment must be odd
    // PCG's reference seeding: step once from zero, add the seed, step again.
    next_u32();
    state_ += seed;
    next_u32();
}

std::uint32_t Random::next_u32() noexcept {
    // PCG32: a 64-bit linear congruential step, then an output permutation (xorshift high, random
    // rotate) that hides the LCG's weak low bits.
    const std::uint64_t old = state_;
    state_ = (old * 6364136223846793005ULL) + increment_;
    const auto xorshifted = static_cast<std::uint32_t>(((old >> 18U) ^ old) >> 27U);
    const auto rotation = static_cast<std::uint32_t>(old >> 59U);
    return (xorshifted >> rotation) | (xorshifted << ((32U - rotation) & 31U));
}

float Random::uniform() noexcept {
    // The top 24 bits fill a float's mantissa exactly: 0, 2^-24, ..., 1 - 2^-24.
    return static_cast<float>(next_u32() >> 8U) * 0x1.0p-24F;
}

float Random::uniform(float low, float high) noexcept {
    return low + ((high - low) * uniform());
}

float Random::gaussian() noexcept {
    // Box-Muller: two uniform samples make two independent Gaussian ones; the second is kept for
    // the next call.
    if (has_spare_) {
        has_spare_ = false;
        return spare_;
    }
    const float u1 = 1.0F - uniform(); // (0, 1]: log(0) would be -infinity
    const float u2 = uniform();
    const float radius = std::sqrt(-2.0F * std::log(u1));
    const float angle = 2.0F * std::numbers::pi_v<float> * u2;
    spare_ = radius * std::sin(angle);
    has_spare_ = true;
    return radius * std::cos(angle);
}

} // namespace sim
