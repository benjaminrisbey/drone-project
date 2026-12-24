// Telling one motor's ESC which way to turn (docs/firmware/3-settings-link.md, "A motor's
// direction"): the settings page asks, with the quad disarmed and the propellers off.
//
// Which way a motor turns is a setting the ESC keeps. DShot has commands for it, and an ESC acts
// on one only while its motor is stopped and only once the same command has come several times
// in a row. So a change is a run of frames, a millisecond apart. app/main.cpp calls next() every
// control step, with the step's time: a step gets a frame once a millisecond has passed since
// the last one's, and the steps between are told to send nothing. Going by the time, not by a
// count of steps, keeps that pace whatever the rate of the steps: with the IMU's 8000 a second
// it is every eighth, and with the 1000 the tick makes when there is no IMU it is every one.
//
//   1. "stop" to every motor, for long enough that a motor the motor test was turning a moment
//      ago has come to rest: the ESC goes by whether the motor is turning, not by what it is sent
//   2. the direction, kRepeats times, to that motor alone
//   3. "save your settings", kRepeats times, to that motor alone
//   4. "stop" again while the ESC stores it and beeps
//
// The ESC answers nothing, so whether it took is seen by spinning the motor. A run that is cut
// short can leave the ESC turning the new way without having stored it, so nothing but arming
// cuts one short: app/main.cpp refuses a save and the loader while one is being sent.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

namespace fw {

class MotorDirection {
public:
    // Frames of "stop" before the commands, and after them, a millisecond each. Two seconds is
    // a guess at the longest a motor with no propeller coasts from the motor test's 15 %.
    static constexpr std::uint32_t kSettleSteps = 2000;
    static constexpr std::uint32_t kRestSteps = 100;
    // Frames in a row for each command. AM32, the firmware on our ESC, acts on the sixth; the
    // rest allow for a damaged frame or two.
    static constexpr std::uint32_t kRepeats = 10;
    static constexpr std::size_t kMotors = 4;

    // The least time from one frame to the next: a millisecond, less enough that the eighth of
    // the IMU's 125 us steps still counts as one after the first, though its clock and the
    // chip's drift apart (60 us is 6 %), and the seventh, 875 us after, never does.
    static constexpr std::uint32_t kFrameGapUs = 940;

    // What one control step does while a change is being sent.
    struct Output {
        std::size_t motor{};     // the motor being told
        std::uint16_t command{}; // the DShot command for it (proto/dshot.hpp), or 0: "stop"
        // False on a step between two frames: this step sends the motors nothing at all.
        bool send{true};
    };

    // Starts a change: `motor` (0 .. 3) is to turn the ESC's normal way, or its reversed way.
    // Returns false, starting nothing, if there is no such motor or another change is still
    // being sent. Asking again for the change that is being sent is fine, and changes nothing:
    // it goes on from where it was.
    bool start(std::size_t motor, bool reversed) noexcept;

    // Ends a change now, wherever it had got to.
    void stop() noexcept;

    [[nodiscard]] bool busy() const noexcept {
        return busy_;
    }

    // Call every control step, with the step's time in microseconds (it may wrap). While a
    // change is being sent: what this step's frame carries, the other three motors getting
    // "stop", or, with less than kFrameGapUs gone since the last frame, that this step sends
    // nothing (Output::send). Otherwise nothing, and the motors are the flight controller's
    // again. Arming ends a change at once.
    [[nodiscard]] std::optional<Output> next(bool disarmed, std::uint32_t now_us) noexcept;

private:
    std::size_t motor_{};
    std::uint32_t step_{};
    std::uint32_t frame_us_{}; // when the last frame went, if one has (frame_sent_)
    bool frame_sent_{};
    bool reversed_{};
    bool busy_{};
};

} // namespace fw
