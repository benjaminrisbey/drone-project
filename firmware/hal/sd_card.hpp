// The microSD card: blocks of 512 bytes, read and written by the chip's SD controller over four
// data lines (SD's "4-bit" bus), its own DMA moving the bytes. So every buffer given here must be
// where that DMA reaches, and where the CPU's data cache doesn't stand between them: in
// .dma_buffers (the linker script says which memory that is). read() and start_write() refuse
// one that isn't.
//
// Starting the card and reading wait for the card, so they are for while the quad is disarmed:
// up to a second for init(), a millisecond or two for a read. The start-up also comes in steps,
// begin() and then step(), each waiting for one command's answer at most: for starting a card
// again from the loop, which can't stop for a second. A write instead starts and then
// runs by itself, and poll() moves it on: the control loop never waits for the card to take or
// store what it was sent, which may be a quarter of a second, now and then. Starting a write and
// moving one on do wait for the card's answer to a command, a few microseconds.
//
// A write that goes wrong isn't the end of the card. The driver stops it, asks the card its
// state until it is ready for data again, and only then says the write failed: the caller may
// send it again. If the card doesn't come back, it is gone, and not ready, until it is started
// again.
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
        Busy,   // a write is going, the card is still storing it, or one that went wrong is
                // being stopped
        Failed, // the last write went wrong, and the card is ready for another. What it was
                // sent may or may not be stored: send it again
        Gone,   // after a write went wrong the card didn't come back: it is not ready, and
                // nothing more is written, until it is started again
    };
    enum class Start : std::uint8_t {
        Working, // step() it
        Ready,   // started: ready() is true
        Failed,  // there is no card, or it didn't answer as an SD card does: not ready, until
                 // begin() tries again
    };

    // Powers the card up and sets it up for 4 bits at 25 MHz. False, leaving it not ready, if
    // there is no card or it didn't answer as an SD card does. It waits up to a second for the
    // card, and feeds no watchdog: it is for start-up, before the watchdog is on. The same as
    // begin() and then step() until it is no longer Working.
    bool init(const SdCardConfig& cfg) noexcept;

    // Begins starting the card, from nothing: whatever it was doing is dropped, and it is not
    // ready until step() says Ready. So not while a write is going.
    void begin(const SdCardConfig& cfg) noexcept;
    // Moves the start-up on by one command at most (two for the card's "application"
    // commands), waiting for its answer: half a millisecond or so at the 400 kHz a card starts
    // at, and less with no card there, which is one that never answers. Between commands the
    // card is given the time it needs, in which this only returns Working.
    Start step() noexcept;

    [[nodiscard]] bool ready() const noexcept;
    // Asks the card its state, and says whether it answered as a card that is ready for a read
    // or a write does. False if it isn't ready(); true, without asking, while a write is going
    // (poll() says how that ends). A few microseconds.
    [[nodiscard]] bool answers() noexcept;
    // Its size, in blocks.
    [[nodiscard]] std::uint32_t blocks() const noexcept;
    // Its CID register: the maker, the product name and the serial number, as the card gave it.
    [[nodiscard]] std::array<std::uint32_t, 4> cid() const noexcept;

    // Reads whole blocks from block `lba` into `out`, waiting. False on any error, while
    // poll() says Busy, or if `out` isn't in .dma_buffers.
    bool read(std::uint32_t lba, std::span<std::uint8_t> out) noexcept;
    // The longest read() waits before it gives the card up, for a caller to plan with.
    static constexpr std::uint32_t kMostReadMs = 125;

    // Starts writing `data`, whole blocks, at block `lba`; `data` must stay as it is until
    // poll() says Idle or Failed. False, starting nothing, while poll() says Busy, once the
    // card is Gone, or if `data` isn't in .dma_buffers. If the card refuses the write's command,
    // that is a write gone wrong like any other: true, and poll() says how it ended.
    bool start_write(std::uint32_t lba, std::span<const std::uint8_t> data) noexcept;

    // Moves a write on: call it often. Returns where it has got to.
    Write poll() noexcept;

    // Writes that went wrong, since init(): each was told to the caller as Failed or Gone.
    [[nodiscard]] std::uint32_t write_failures() const noexcept;
};

} // namespace hal
