// A serial port that never makes the caller wait. Received bytes are queued by the interrupt
// handler until read; written bytes are queued and sent by the interrupt handler, so a burst of
// logging or a settings reply can never stall the control loop.
#pragma once

#include "hal/gpio.hpp"

#include <proto/ring_buffer.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace hal {

struct UartConfig {
    std::uint8_t index{}; // 1 for USART1, 2 for USART2, ...
    std::uint32_t baud{};
    Pin tx{};
    Pin rx{};
    std::uint8_t af{};    // the pins' alternate function for this UART
    bool rx_pullup{true}; // keeps an unplugged RX line idle-high instead of picking up noise
    // The interrupt's priority: a lower number interrupts a higher one. A fast port needs a more
    // urgent one: a byte that finishes arriving before the last one was collected is lost.
    std::uint8_t priority{5};
};

class Uart {
public:
    // Sets the port up and starts receiving. Returns false for a UART the chip doesn't have.
    bool init(const UartConfig& cfg) noexcept;

    // Queues bytes to send and returns how many fitted (the rest are dropped and counted).
    std::size_t write(std::span<const std::uint8_t> bytes) noexcept;

    // Takes the next received byte, if there is one.
    bool read(std::uint8_t& byte) noexcept;

    // The same, with when the byte arrived: hal::micros() as the interrupt handler took it from
    // the port. So a pause on the wire is seen as it was, however late the caller collects.
    bool read(std::uint8_t& byte, std::uint32_t& arrived_us) noexcept;

    // Bytes lost since start-up: those received with the queue full, plus one per hardware
    // overrun (an overrun loses at least one byte, and can lose more).
    [[nodiscard]] std::uint32_t rx_lost() const noexcept {
        return rx_lost_;
    }
    // Bytes dropped by write() because the queue was full.
    [[nodiscard]] std::uint32_t tx_dropped() const noexcept {
        return tx_dropped_;
    }

    // For the chip's interrupt handler only.
    void on_interrupt() noexcept;

private:
    struct Received {
        std::uint8_t byte{};
        std::uint32_t arrived_us{};
    };

    std::uintptr_t regs_{}; // the peripheral's base address
    proto::RingBuffer<Received, 512> rx_;
    proto::RingBuffer<std::uint8_t, 512> tx_;
    volatile std::uint32_t rx_lost_{};
    std::uint32_t tx_dropped_{};
};

} // namespace hal
