// The H743's eight serial ports (USART1, 2, 3 and 6; UART4, 5, 7 and 8), each driven by its
// interrupt: "a byte arrived" queues it, "ready for the next byte" sends the next queued one and
// is switched off when the queue runs dry.
//
// The H7's USART (RM0433, chapter 48): what is read and what is written have a register each (RDR
// and TDR), the flags are in ISR, and an error flag stays set, and keeps the interrupt coming,
// until its bit is written to ICR. Each port also has a FIFO, left off: a byte is handed over as
// it arrives.

#include "hal/uart.hpp"

#include "chip/stm32h7/clocks.hpp"
#include "hal/time.hpp"

#include <array>
#include <stm32h7xx.h>

namespace {

std::array<hal::Uart*, 9> g_uarts{}; // by USART number, for the interrupt handlers

USART_TypeDef* regs(std::uintptr_t base) noexcept {
    return reinterpret_cast<USART_TypeDef*>(base);
}

void serve(std::size_t index) noexcept {
    if (g_uarts[index] != nullptr) {
        g_uarts[index]->on_interrupt();
    }
}

} // namespace

extern "C" void USART1_IRQHandler() {
    serve(1);
}
extern "C" void USART2_IRQHandler() {
    serve(2);
}
extern "C" void USART3_IRQHandler() {
    serve(3);
}
extern "C" void UART4_IRQHandler() {
    serve(4);
}
extern "C" void UART5_IRQHandler() {
    serve(5);
}
extern "C" void USART6_IRQHandler() {
    serve(6);
}
extern "C" void UART7_IRQHandler() {
    serve(7);
}
extern "C" void UART8_IRQHandler() {
    serve(8);
}

namespace hal {

bool Uart::init(const UartConfig& cfg) noexcept {
    // USART1 and USART6 are on APB2; the rest are on APB1, in the "L" half of its enable register.
    struct Usart {
        std::uintptr_t base;
        IRQn_Type irq;
        std::uint32_t enable;
        bool apb2;
    };
    constexpr std::array<Usart, 9> kPorts{{
        {},
        {USART1_BASE, USART1_IRQn, RCC_APB2ENR_USART1EN, true},
        {USART2_BASE, USART2_IRQn, RCC_APB1LENR_USART2EN, false},
        {USART3_BASE, USART3_IRQn, RCC_APB1LENR_USART3EN, false},
        {UART4_BASE, UART4_IRQn, RCC_APB1LENR_UART4EN, false},
        {UART5_BASE, UART5_IRQn, RCC_APB1LENR_UART5EN, false},
        {USART6_BASE, USART6_IRQn, RCC_APB2ENR_USART6EN, true},
        {UART7_BASE, UART7_IRQn, RCC_APB1LENR_UART7EN, false},
        {UART8_BASE, UART8_IRQn, RCC_APB1LENR_UART8EN, false},
    }};
    if (cfg.index == 0 || cfg.index >= kPorts.size()) {
        return false;
    }
    const Usart& port = kPorts[cfg.index];

    // Read the register just written back: the clock needs a moment before the USART is usable.
    if (port.apb2) {
        RCC->APB2ENR |= port.enable;
        (void)RCC->APB2ENR;
    } else {
        RCC->APB1LENR |= port.enable;
        (void)RCC->APB1LENR;
    }
    regs_ = port.base;
    g_uarts[cfg.index] = this;

    gpio_alternate(cfg.tx, cfg.af);
    gpio_alternate(cfg.rx, cfg.af, cfg.rx_pullup ? Pull::Up : Pull::None);

    USART_TypeDef* u = regs(regs_);
    u->CR1 = 0; // off: the rest can only be set while it is
    u->CR2 = 0; // 1 stop bit
    u->CR3 = 0;
    // 16x oversampling: BRR is the port's clock over the baud rate, rounded. The port's clock is
    // its bus's, which is what RCC_D2CCIP2R selects after reset.
    const std::uint32_t bus = chip::apb_hz(port.apb2);
    u->BRR = (bus + (cfg.baud / 2U)) / cfg.baud;
    u->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE;

    NVIC_SetPriority(port.irq, cfg.priority);
    NVIC_EnableIRQ(port.irq);
    return true;
}

std::size_t Uart::write(std::span<const std::uint8_t> bytes) noexcept {
    const std::size_t queued = tx_.push(bytes);
    tx_dropped_ += static_cast<std::uint32_t>(bytes.size() - queued);
    if (queued > 0) {
        regs(regs_)->CR1 |= USART_CR1_TXEIE_TXFNFIE; // the interrupt takes it from here
    }
    return queued;
}

bool Uart::read(std::uint8_t& byte) noexcept {
    std::uint32_t arrived_us = 0;
    return read(byte, arrived_us);
}

bool Uart::read(std::uint8_t& byte, std::uint32_t& arrived_us) noexcept {
    Received received;
    if (!rx_.pop(received)) {
        return false;
    }
    byte = received.byte;
    arrived_us = received.arrived_us;
    return true;
}

void Uart::on_interrupt() noexcept {
    USART_TypeDef* u = regs(regs_);
    const std::uint32_t isr = u->ISR;
    constexpr std::uint32_t kErrors = USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE;
    if ((isr & kErrors) != 0) {
        u->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        if ((isr & USART_ISR_ORE) != 0) {
            rx_lost_ = rx_lost_ + 1;
        }
    }
    if ((isr & USART_ISR_RXNE_RXFNE) != 0) {
        const auto byte = static_cast<std::uint8_t>(u->RDR); // reading it clears the flag
        // Timed here, as it arrives, not when the loop collects it: see read().
        if (!rx_.push({.byte = byte, .arrived_us = micros()})) {
            rx_lost_ = rx_lost_ + 1;
        }
    }
    if ((u->CR1 & USART_CR1_TXEIE_TXFNFIE) != 0 && (isr & USART_ISR_TXE_TXFNF) != 0) {
        std::uint8_t byte = 0;
        if (tx_.pop(byte)) {
            u->TDR = byte;
        } else {
            u->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
        }
    }
}

} // namespace hal
