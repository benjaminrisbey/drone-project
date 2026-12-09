// The F411's USART1, USART2 and USART6, each driven by its interrupt: "a byte arrived" (RXNE)
// queues it, "ready for the next byte" (TXE) sends the next queued one and is switched off when
// the queue runs dry.

#include "hal/uart.hpp"

#include "chip/stm32f4/clocks.hpp"

#include <array>
#include <stm32f4xx.h>

namespace {

std::array<hal::Uart*, 7> g_uarts{}; // by USART number, for the interrupt handlers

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
extern "C" void USART6_IRQHandler() {
    serve(6);
}

namespace hal {

bool Uart::init(const UartConfig& cfg) noexcept {
    IRQn_Type irq{};
    bool apb2 = false;
    switch (cfg.index) {
    case 1:
        RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
        regs_ = USART1_BASE;
        irq = USART1_IRQn;
        apb2 = true;
        break;
    case 2:
        RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
        regs_ = USART2_BASE;
        irq = USART2_IRQn;
        break;
    case 6:
        RCC->APB2ENR |= RCC_APB2ENR_USART6EN;
        regs_ = USART6_BASE;
        irq = USART6_IRQn;
        apb2 = true;
        break;
    default:
        return false;
    }
    // Read the register just written back: the clock needs a moment before the USART is usable.
    (void)(apb2 ? RCC->APB2ENR : RCC->APB1ENR);
    g_uarts[cfg.index] = this;

    gpio_alternate(cfg.tx, cfg.af);
    gpio_alternate(cfg.rx, cfg.af, cfg.rx_pullup ? Pull::Up : Pull::None);

    USART_TypeDef* u = regs(regs_);
    u->CR1 = 0;
    u->CR2 = 0; // 1 stop bit
    u->CR3 = 0;
    // 16x oversampling: BRR is the bus clock over the baud rate, rounded, with 4 bits of fraction.
    const std::uint32_t bus = chip::apb_hz(apb2);
    u->BRR = (bus + (cfg.baud / 2U)) / cfg.baud;
    u->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    NVIC_SetPriority(irq, cfg.priority);
    NVIC_EnableIRQ(irq);
    return true;
}

std::size_t Uart::write(std::span<const std::uint8_t> bytes) noexcept {
    const std::size_t queued = tx_.push(bytes);
    tx_dropped_ += static_cast<std::uint32_t>(bytes.size() - queued);
    if (queued > 0) {
        regs(regs_)->CR1 |= USART_CR1_TXEIE; // the interrupt takes it from here
    }
    return queued;
}

bool Uart::read(std::uint8_t& byte) noexcept {
    return rx_.pop(byte);
}

void Uart::on_interrupt() noexcept {
    USART_TypeDef* u = regs(regs_);
    const std::uint32_t sr = u->SR;
    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0) {
        // Reading SR then DR clears RXNE and the error flags together.
        const auto byte = static_cast<std::uint8_t>(u->DR);
        if ((sr & USART_SR_ORE) != 0) {
            rx_lost_ = rx_lost_ + 1;
        }
        if ((sr & USART_SR_RXNE) != 0 && !rx_.push(byte)) {
            rx_lost_ = rx_lost_ + 1;
        }
    }
    if ((u->CR1 & USART_CR1_TXEIE) != 0 && (sr & USART_SR_TXE) != 0) {
        std::uint8_t byte = 0;
        if (tx_.pop(byte)) {
            u->DR = byte;
        } else {
            u->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

} // namespace hal
