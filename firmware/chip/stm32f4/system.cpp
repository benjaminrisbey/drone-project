// Pin interrupts (EXTI), the settings' flash sector and restarting, on the STM32F411.

#include "hal/system.hpp"

#include <array>
#include <stm32f4xx.h>

extern "C" {
// From the linker script: the flash sector kept for the settings.
extern const std::uint8_t __settings_start[];
extern const std::uint8_t __settings_end[];
}

namespace {

std::array<hal::EdgeCallback, 16> g_exti_callbacks{}; // by line, which is the pin number

void serve_lines(std::uint32_t first, std::uint32_t last) noexcept {
    for (std::uint32_t line = first; line <= last; ++line) {
        const std::uint32_t bit = 1U << line;
        if ((EXTI->PR & bit) != 0) {
            EXTI->PR = bit; // writing 1 clears it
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

// The settings' sector number, from its address (sectors 0-3 are 16 KiB, 4 is 64 KiB, then
// 128 KiB each from 0x08020000).
std::uint32_t sector_of(std::uintptr_t address) noexcept {
    const std::uintptr_t offset = address - FLASH_BASE;
    if (offset < 0x10000U) {
        return static_cast<std::uint32_t>(offset / 0x4000U);
    }
    if (offset < 0x20000U) {
        return 4;
    }
    return static_cast<std::uint32_t>(4U + (offset / 0x20000U));
}

bool flash_wait() noexcept {
    while ((FLASH->SR & FLASH_SR_BSY) != 0) {
    }
    constexpr std::uint32_t kErrors =
        FLASH_SR_OPERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_PGPERR | FLASH_SR_PGSERR;
    return (FLASH->SR & kErrors) == 0;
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
    if (g_exti_callbacks[line] != nullptr) {
        return false;
    }
    gpio_input(pin, Pull::Down);
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    // Each line listens to one port's pin of that number: 4 bits per line in EXTICR[line / 4].
    const std::uint32_t reg = line / 4U;
    const std::uint32_t shift = 4U * (line % 4U);
    SYSCFG->EXTICR[reg] =
        (SYSCFG->EXTICR[reg] & ~(0xFU << shift)) | (static_cast<std::uint32_t>(pin.port) << shift);
    g_exti_callbacks[line] = callback;
    const std::uint32_t bit = 1U << line;
    if (rising) {
        EXTI->RTSR |= bit;
        EXTI->FTSR &= ~bit;
    } else {
        EXTI->FTSR |= bit;
        EXTI->RTSR &= ~bit;
    }
    EXTI->PR = bit;
    EXTI->IMR |= bit;
    const IRQn_Type irq = exti_irq(line);
    NVIC_SetPriority(irq, priority);
    NVIC_EnableIRQ(irq);
    return true;
}

std::span<const std::uint8_t> settings_flash() noexcept {
    return {__settings_start, static_cast<std::size_t>(__settings_end - __settings_start)};
}

bool settings_flash_write(std::span<const std::uint8_t> bytes) noexcept {
    const auto region = settings_flash();
    if (bytes.size() > region.size()) {
        return false;
    }
    const auto start = reinterpret_cast<std::uintptr_t>(region.data());

    if ((FLASH->CR & FLASH_CR_LOCK) != 0) {
        FLASH->KEYR = 0x45670123U; // the unlock sequence from the reference manual
        FLASH->KEYR = 0xCDEF89ABU;
    }
    // Wait for anything the flash is still doing, then clear the error flags it (or an earlier
    // failed write, or a debugger) left behind: only this write's own errors may stop it. An old
    // flag counted here would skip the programming after the erase, and lose the saved settings.
    while ((FLASH->SR & FLASH_SR_BSY) != 0) {
    }
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_OPERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR |
                FLASH_SR_PGPERR | FLASH_SR_PGSERR; // clear old flags

    // Erase the sector, 32 bits at a time (the fastest setting at 3.3 V without a separate
    // programming supply).
    FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_SER | (sector_of(start) << FLASH_CR_SNB_Pos);
    FLASH->CR |= FLASH_CR_STRT;
    bool ok = flash_wait();
    FLASH->CR = 0;

    // Program it a word at a time. The last word is padded with 0xFF, as erased flash reads.
    FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
    for (std::size_t i = 0; ok && i < bytes.size(); i += 4) {
        std::uint32_t word = 0xFFFFFFFFU;
        for (std::size_t b = 0; b < 4 && i + b < bytes.size(); ++b) {
            word &= ~(0xFFU << (8U * b));
            word |= static_cast<std::uint32_t>(bytes[i + b]) << (8U * b);
        }
        *reinterpret_cast<volatile std::uint32_t*>(start + i) = word;
        ok = flash_wait();
    }
    FLASH->CR = FLASH_CR_LOCK;

    // The flash's data cache may still hold the old contents: flush it.
    FLASH->ACR &= ~FLASH_ACR_DCEN;
    FLASH->ACR |= FLASH_ACR_DCRST;
    FLASH->ACR &= ~FLASH_ACR_DCRST;
    FLASH->ACR |= FLASH_ACR_DCEN;

    for (std::size_t i = 0; ok && i < bytes.size(); ++i) {
        ok = region[i] == bytes[i];
    }
    return ok;
}

void system_reset() noexcept {
    NVIC_SystemReset();
}

} // namespace hal
