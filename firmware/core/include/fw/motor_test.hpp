// The settings page's motor test (docs/firmware/3-settings-link.md, "The motor test"): it spins
// chosen motors a little with the quad disarmed, to check each motor's place and direction with
// the propellers off (roadmap A3 and A4.2).
//
// Each request holds for half a second, and the page repeats it while a motor should turn. So a
// page that stops asking (closed, crashed, cable pulled out) stops the motors. Arming ends the
// test too, and so does stop(), which saving uses because the flash erase stops the program.
#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace fw {

class MotorTest {
public:
    // The most it spins a motor, out of 1: enough to see which way it turns, and well under what
    // lifts the quad if a propeller was left on.
    static constexpr float kMax = 0.15F;
    // How long one request holds.
    static constexpr std::uint32_t kHoldMs = 500;

    // Spins the motors at these values (0 .. 1 each, in motor order) for the next kHoldMs. Each is
    // held within 0 .. kMax, and NaN counts as 0. Returns the values it will use.
    std::array<float, 4> request(const std::array<float, 4>& values, std::uint32_t now_ms) noexcept;

    // Ends the test now.
    void stop() noexcept;

    // What the motors get while the test runs, in place of the flight controller's outputs: the
    // last request's values, if it is under kHoldMs old and the quad is disarmed. Otherwise the
    // test is over, and stays over until the next request, even if the quad disarms again.
    [[nodiscard]] std::optional<std::array<float, 4>> commands(std::uint32_t now_ms,
                                                               bool disarmed) noexcept;

private:
    std::array<float, 4> values_{};
    std::uint32_t requested_ms_{};
    bool running_{};
};

} // namespace fw
