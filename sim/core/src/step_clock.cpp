#include "sim/step_clock.hpp"

#include <algorithm>

namespace sim {

int StepClock::advance(float frame_time) {
    if (paused_) {
        return 0;
    }
    accumulator_ += std::clamp(frame_time, 0.0F, kMaxFrameTime);
    int steps = 0;
    while (accumulator_ >= kStepDt) { // >=: exactly one step's worth is a whole step
        accumulator_ -= kStepDt;
        ++steps;
    }
    total_steps_ += steps;
    return steps;
}

void StepClock::toggle_pause() {
    paused_ = !paused_;
}

bool StepClock::paused() const {
    return paused_;
}

void StepClock::reset() {
    accumulator_ = 0.0F; // the leftover belongs to the run being thrown away
    total_steps_ = 0;
}

int StepClock::total_steps() const {
    return total_steps_;
}

} // namespace sim
