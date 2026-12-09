#pragma once

namespace sim {

// Measures how often something happens per second of real time: in the windows, the steps the
// loop runs, to show they really come at 1 kHz. The figure updates once a second.
class RateCounter {
public:
    // Counts `events` that happened over the last `seconds`. Once a second or more has been
    // counted, the rate becomes the events over the time counted (the last frame usually takes it
    // a little past the second), and both counts start again.
    void add(int events, float seconds);

    // The latest rate, in events per second: 0 until a whole second has been counted.
    [[nodiscard]] float rate() const;

private:
    int events_{};
    float seconds_{};
    float rate_{};
};

} // namespace sim
