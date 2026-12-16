// Pin interrupts (EXTI) and restarting, on the STM32H743.
//
// Not here yet: the settings' flash sector, settings_flash() and settings_flash_write(), which
// is step 6 of the Lucid's plan (docs/firmware/5-lucid-h7.md). Nothing built for the board calls
// them until then.
//
// The H7's EXTI is the F4's with its registers renamed and moved (RM0433, chapter 20): the
// sixteen pin lines are in the registers numbered 1, and the CPU's mask and pending registers
// sit apart from the edge selection.

#include "hal/system.hpp"

#include <array>
#include <stm32h7xx.h>

namespace {

std::array<hal::EdgeCallback, 16> g_exti_callbacks{}; // by line, which is the pin number

void serve_lines(std::uint32_t first, std::uint32_t last) noexcept {
    for (std::uint32_t line = first; line <= last; ++line) {
        const std::uint32_t bit = 1U << line;
        if ((EXTI->PR1 & bit) != 0) {
            EXTI->PR1 = bit; // writing 1 clears it
            if (g_exti_callbacks[line] != nullptr) {
                g_exti_callbacks[line]();
            }
        }
    }
}

IRQn_Type exti_irq(std::uint8_t line) noexcept {
    switch (line) {
    case 0:
        return EXTI0_IRQn;
    case 1:
        return EXTI1_IRQn;
    case 2:
        return EXTI2_IRQn;
    case 3:
        return EXTI3_IRQn;
    case 4:
        return EXTI4_IRQn;
    default:
        return line <= 9 ? EXTI9_5_IRQn : EXTI15_10_IRQn;
    }
}

} // namespace

extern "C" void EXTI0_IRQHandler() {
    serve_lines(0, 0);
}
extern "C" void EXTI1_IRQHandler() {
    serve_lines(1, 1);
}
extern "C" void EXTI2_IRQHandler() {
    serve_lines(2, 2);
}
extern "C" void EXTI3_IRQHandler() {
    serve_lines(3, 3);
}
extern "C" void EXTI4_IRQHandler() {
    serve_lines(4, 4);
}
extern "C" void EXTI9_5_IRQHandler() {
    serve_lines(5, 9);
}
extern "C" void EXTI15_10_IRQHandler() {
    serve_lines(10, 15);
}

namespace hal {

bool exti_enable(Pin pin, bool rising, EdgeCallback callback, std::uint8_t priority) noexcept {
    const std::uint8_t line = pin.number;
    if (line >= g_exti_callbacks.size() || g_exti_callbacks[line] != nullptr) {
        return false;
    }
    gpio_input(pin, Pull::Down);
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    // Each line listens to one port's pin of that number: 4 bits per line in EXTICR[line / 4].
    const std::uint32_t reg = line / 4U;
    const std::uint32_t shift = 4U * (line % 4U);
    SYSCFG->EXTICR[reg] =
        (SYSCFG->EXTICR[reg] & ~(0xFU << shift)) | (static_cast<std::uint32_t>(pin.port) << shift);
    g_exti_callbacks[line] = callback;
    const std::uint32_t bit = 1U << line;
    if (rising) {
        EXTI->RTSR1 |= bit;
        EXTI->FTSR1 &= ~bit;
    } else {
        EXTI->FTSR1 |= bit;
        EXTI->RTSR1 &= ~bit;
    }
    EXTI->PR1 = bit;
    EXTI->IMR1 |= bit;
    const IRQn_Type irq = exti_irq(line);
    NVIC_SetPriority(irq, priority);
    NVIC_EnableIRQ(irq);
    return true;
}

void system_reset() noexcept {
    NVIC_SystemReset();
}

} // namespace hal
