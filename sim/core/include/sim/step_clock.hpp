#pragma once

// The fixed-step clock: physics and control run in steps of exactly kStepDt, however fast the
// window draws. Each frame's time goes into an accumulator, the clock hands out the whole steps it
// pays for, and what's left waits for the next frame.

namespace sim {

// Physics and control run 8000 times a second: the rate the firmware flies our board at, a step
// for each sample its gyro chip gives (firmware/app/main.cpp), so the controller here is given
// the step it is given there.
inline constexpr int kStepHz = 8000;
inline constexpr float kStepDt = 1.0F / static_cast<float>(kStepHz); // seconds: 125 us
inline constexpr float kMaxFrameTime = 0.25F; // seconds: the most one frame may add

class StepClock {
public:
    // The steps to run for a frame that took frame_time seconds: none while paused. A frame
    // counts for at most kMaxFrameTime, so one slow frame can't snowball.
    int advance(float frame_time);

    void toggle_pause(); // pause, or carry on
    [[nodiscard]] bool paused() const;

    // Starts again: the accumulator emptied and the step count zeroed. Paused stays paused.
    void reset();

    // The steps handed out since the clock was made or reset.
    [[nodiscard]] int total_steps() const;

private:
    float accumulator_{}; // frame time not simulated yet, in seconds
    int total_steps_{};
    bool paused_{};
};

} // namespace sim
