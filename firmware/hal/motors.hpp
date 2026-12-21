// The four motor outputs to the ESC. Which timer, pins and DMA they use is the board's business,
// so each board implements this in its own folder (bsp/<board>/motors.cpp).
//
// Propellers off for anything on the bench: CONTRIBUTING.md, "Safety".
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace hal {

enum class MotorProtocol : std::uint8_t {
    Pwm,      // 1000 .. 2000 us pulses at 400 Hz: the simplest, and any ESC understands it
    Dshot300, // DShot at half speed: the one to try first
    Dshot600, // what Betaflight uses on our ESC
};

class Motors {
public:
    // Starts the outputs, all stopped. False if they couldn't be: nothing is then sent.
    bool init(MotorProtocol protocol) noexcept;

    // Sends the four commands, each 0 .. 1 in motor order (fc::MotorOutputs); 0 stops the motor.
    // With DShot this starts one frame; call it once per control step.
    void write(const std::array<float, 4>& commands) noexcept;

    // Sends one motor's ESC a DShot command (proto/dshot.hpp: a number from 1 to 47, such as
    // "turn the other way"), and the other three "stop". One frame, as write() sends: call it in
    // write()'s place for that step. Returns false, having sent nothing, if the outputs are PWM,
    // which has no commands, if `motor` isn't 0 .. 3, or if `command` isn't a command.
    bool write_command(std::size_t motor, std::uint16_t command) noexcept;

    // The same command to all four motors in one frame, as for the DShot beacon.
    bool write_command_to_all(std::uint16_t command) noexcept;

    // Forces every motor line low at once, whatever the outputs were doing, and keeps it low until
    // init() runs again: no more frames or pulses, so the ESC stops the motors. For the fault
    // handler (hal/fault.hpp), so it uses no state, only the chip's registers.
    static void stop_now() noexcept;

    // Frames skipped because the one before hadn't finished sending (DShot only): asked for
    // within the few tens of microseconds a frame takes.
    [[nodiscard]] std::uint32_t skipped() const noexcept {
        return skipped_;
    }

    // Times the outputs were started afresh because a frame never finished (DShot only): long
    // after it should have ended, its DMA was still going, which means the DMA or its timer
    // had stopped. Without that every later frame would be skipped, and the ESC, hearing
    // nothing, would stop the motors. It should stay 0.
    [[nodiscard]] std::uint32_t restarts() const noexcept {
        return restarts_;
    }

private:
    // DShot only: starts one frame, these 16 bits for each motor (proto::dshot_frame).
    void send_frames(const std::array<std::uint16_t, 4>& frames) noexcept;

    MotorProtocol protocol_{MotorProtocol::Pwm};
    std::uint32_t skipped_{};
    std::uint32_t restarts_{};
    std::uint32_t frame_started_us_{};
    bool started_{};
};

} // namespace hal
