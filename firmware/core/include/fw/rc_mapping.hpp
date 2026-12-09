// The radio's channels, in microseconds, into the flight controller's RcInput.
//
// Channel order is the Boxer's ELRS default, AETR: 1 roll, 2 pitch, 3 throttle, 4 yaw, then
// 5 the ARM switch and 6 the mode switch (low acro, middle angle, high angle plus the RTH flag).
// The sticks get the same deadband and expo as the simulator's radio (sim/core/src/radio.cpp),
// so the quad feels the same on the bench as in the sim.
#pragma once

#include <fc/types.hpp>

#include <cstdint>
#include <span>

namespace fw {

struct ChannelMap {
    std::uint8_t roll{0};
    std::uint8_t pitch{1};
    std::uint8_t throttle{2};
    std::uint8_t yaw{3};
    std::uint8_t arm{4};
    std::uint8_t mode{5};
};

// A channel's pulse as -1 .. +1: 1000 us is -1, 1500 is 0, 2000 is +1 (held inside).
[[nodiscard]] float channel_to_unit(std::uint16_t us) noexcept;

// The pilot's input from the channels. A channel the radio didn't send counts as centred, except
// the throttle and the arm switch, which count as low: a missing mode channel means angle mode.
// `link_ok` is passed straight through: the link watchdog decides it.
[[nodiscard]] fc::RcInput rc_from_channels(std::span<const std::uint16_t> channels_us, bool link_ok,
                                           const ChannelMap& map = {}) noexcept;

} // namespace fw
