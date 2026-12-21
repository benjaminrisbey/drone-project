// First-order low-pass ("PT1") filters, as Betaflight uses on the gyro and on the D term; two of
// them in a row ("PT2"), as it uses on the accelerometer; and three ("PT3"), as it uses on the
// sticks.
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

// Two PT1 filters, one feeding the other, per axis ("PT2"). Past the cut-off a PT1 shrinks a
// signal in proportion to its frequency; this one by the square of it, so vibration at ten
// times the cut-off comes through at about a fortieth where a PT1 leaves a tenth. Each of the
// two is set up for a higher cut-off (kPt2CutoffCorrection times it), so that together they
// are 3 dB down at cutoff_hz, as Betaflight's is (pt2FilterGain).
inline constexpr float kPt2CutoffCorrection = 1.553774F; // 1 / sqrt(sqrt 2 - 1)

class Pt2Filter3 {
public:
    // Passes its input straight through until it is given a cut-off.
    Pt2Filter3() = default;
    Pt2Filter3(float cutoff_hz, float dt) noexcept;

    // A cut-off of 0 or less means no filtering. Keeps the current output.
    void configure(float cutoff_hz, float dt) noexcept;
    Vec3 apply(Vec3 input) noexcept;
    // Both stages set to `value`, as if the input had been that for a long time.
    void reset(Vec3 value = {}) noexcept;
    [[nodiscard]] Vec3 value() const noexcept;

private:
    Pt1Filter3 first_;
    Pt1Filter3 second_;
};

// Three PT1 filters in a row ("PT3"), for one number. A step in comes out as a smooth S with no
// corner at its start, which is what a stick reading that arrives in steps, a few hundred a
// second, needs before a loop that runs thousands of times a second acts on it. Each of the three
// is set up for kPt3CutoffCorrection times the cut-off, so that together they are 3 dB down at
// cutoff_hz, as Betaflight's is (pt3FilterGain).
inline constexpr float kPt3CutoffCorrection = 1.961459F; // 1 / sqrt(cbrt 2 - 1)

class Pt3Filter {
public:
    // Passes its input straight through until it is given a cut-off.
    Pt3Filter() = default;
    Pt3Filter(float cutoff_hz, float dt) noexcept;

    // A cut-off of 0 or less means no filtering. Keeps the current output.
    void configure(float cutoff_hz, float dt) noexcept;
    float apply(float input) noexcept;
    // All three stages set to `value`, as if the input had been that for a long time.
    void reset(float value = 0.0F) noexcept;
    [[nodiscard]] float value() const noexcept;

private:
    std::array<Pt1Filter, 3> stages_{};
};

} // namespace fc
