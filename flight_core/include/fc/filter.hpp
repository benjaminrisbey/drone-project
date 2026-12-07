// First-order low-pass ("PT1") filters (roadmap A1.7), as Betaflight uses on the gyro and on the
// D term.
#pragma once

#include "fc/types.hpp"

#include <array>

namespace fc {

class Pt1Filter {
public:
    // A filter that passes its input straight through until it is given a cut-off.
    Pt1Filter() = default;
    Pt1Filter(float cutoff_hz, float dt) noexcept;

    // Sets the cut-off frequency for a filter fed every dt seconds: below it signals pass, above it
    // they shrink (to 1/sqrt 2 at the cut-off itself, -3 dB). A cut-off of 0 or less means no
    // filtering. Keeps the current output.
    void configure(float cutoff_hz, float dt) noexcept;

    // Feeds one sample in and returns the new output:
    //   out += k (in - out),  k = 1 - e^(-dt / RC),  RC = 1 / (2 pi cutoff)
    // That k is the exact step of the continuous filter, so a step input reaches 63 % after one
    // time constant RC. (Betaflight uses dt / (RC + dt), which is close for low cut-offs.)
    float apply(float input) noexcept;

    // Sets the output to `value`, so the next sample starts from there.
    void reset(float value = 0.0F) noexcept;

    [[nodiscard]] float value() const noexcept;
    [[nodiscard]] float gain() const noexcept;

private:
    float k_{1.0F};
    float out_{};
};

// Three PT1 filters with the same cut-off, one per axis: for the gyro.
class Pt1Filter3 {
public:
    Pt1Filter3() = default;
    Pt1Filter3(float cutoff_hz, float dt) noexcept;

    void configure(float cutoff_hz, float dt) noexcept;
    Vec3 apply(Vec3 input) noexcept;
    void reset(Vec3 value = {}) noexcept;
    [[nodiscard]] Vec3 value() const noexcept;

private:
    std::array<Pt1Filter, 3> axes_{};
};

} // namespace fc
