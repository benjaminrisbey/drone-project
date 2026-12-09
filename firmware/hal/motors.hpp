// The four motor outputs to the ESC. Which timer, pins and DMA they use is the board's business,
// so each board implements this in its own folder (bsp/<board>/motors.cpp).
//
// Propellers off for anything on the bench: CONTRIBUTING.md, "Safety".
#pragma once

#include <array>
#include <cstdint>

namespace hal {

enum class MotorProtocol : std::uint8_t {
    Pwm,      // 1000 .. 2000 us pulses at 400 Hz: the simplest, and any ESC understands it
    Dshot300, // DShot at half speed: the one to try first
    Dshot600, // what Betaflight uses on our ESC
};

class Motors {
public:
    // Starts the outputs, all stopped.
    bool init(MotorProtocol protocol) noexcept;

    // Sends the four commands, each 0 .. 1 in motor order (fc::MotorOutputs); 0 stops the motor.
    // With DShot this starts one frame; call it once per control step.
    void write(const std::array<float, 4>& commands) noexcept;

    // Forces every motor line low at once, whatever the outputs were doing, and keeps it low until
    // init() runs again: no more frames or pulses, so the ESC stops the motors. For the fault
    // handler (hal/fault.hpp), so it uses no state, only the chip's registers.
    static void stop_now() noexcept;

    // Frames skipped because the one before hadn't finished sending (DShot only).
    [[nodiscard]] std::uint32_t skipped() const noexcept {
        return skipped_;
    }

private:
    MotorProtocol protocol_{MotorProtocol::Pwm};
    std::uint32_t skipped_{};
};

} // namespace hal
