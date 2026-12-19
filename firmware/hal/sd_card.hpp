// The microSD card: blocks of 512 bytes, read and written by the chip's SD controller over four
// data lines (SD's "4-bit" bus), its own DMA moving the bytes. So every buffer given here must be
// where that DMA reaches: in .dma_buffers (the linker script says which memory that is).
//
// Starting the card and reading wait for the card, so they are for while the quad is disarmed:
// up to a second for init(), a millisecond or two for a read. A write instead starts and then
// runs by itself, and poll() moves it on: the control loop never waits for the card to take or
// store what it was sent, which may be a quarter of a second, now and then. Starting a write and
// moving one on do wait for the card's answer to a command, a few microseconds.
#pragma once

#include "hal/gpio.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace hal {

inline constexpr std::size_t kSdBlock = 512;

struct SdCardConfig {
    Pin clock{};
    Pin command{};
    std::array<Pin, 4> data{};
    std::uint8_t af{}; // the pins' alternate function for the SD controller
};

class SdCard {
public:
    enum class Write : std::uint8_t {
        Idle,   // nothing being written: the last write, if any, is stored on the card
        Busy,   // a write is going, or the card is still storing it
        Failed, // the last write went wrong; nothing more will be written
    };

    // Powers the card up and sets it up for 4 bits at 25 MHz. False, leaving it off, if there
    // is no card or it didn't answer as an SD card does. It waits up to a second for the card,
    // and feeds no watchdog: it is for start-up, before the watchdog is on.
    bool init(const SdCardConfig& cfg) noexcept;

    [[nodiscard]] bool ready() const noexcept;
    // Its size, in blocks.
    [[nodiscard]] std::uint32_t blocks() const noexcept;
    // Its CID register: the maker, the product name and the serial number, as the card gave it.
    [[nodiscard]] std::array<std::uint32_t, 4> cid() const noexcept;

    // Reads whole blocks from block `lba` into `out`, waiting. False on any error, or while a
    // write is still going.
    bool read(std::uint32_t lba, std::span<std::uint8_t> out) noexcept;
    // The longest read() waits before it gives the card up, for a caller to plan with.
    static constexpr std::uint32_t kMostReadMs = 125;

    // Starts writing `data`, whole blocks, at block `lba`; `data` must stay as it is until the
    // write is done. False, starting nothing, while another write is going, or once one failed.
    bool start_write(std::uint32_t lba, std::span<const std::uint8_t> data) noexcept;

    // Moves a write on: call it often. Returns where it has got to.
    Write poll() noexcept;
};

} // namespace hal
