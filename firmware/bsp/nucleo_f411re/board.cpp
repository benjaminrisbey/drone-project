// The Nucleo-F411RE's clock set-up (roadmap A2.2; RM0383, chapter 6, "Reset and clock control").
//
// After reset the chip runs from its internal 16 MHz oscillator (HSI). This starts the PLL and
// switches to it:
//
//   input 8 MHz (HSE) / M 4 = 2 MHz -> x N 100 = 200 MHz -> / P 2 = 100 MHz system clock
//
// AHB runs at 100 MHz, APB2 at 100 MHz, APB1 at 50 MHz (its limit); the timers on APB1 get twice
// that, 100 MHz. At 100 MHz and 3.3 V the flash needs 3 wait states, set before switching up.

#include "board.hpp"

#include <stm32f4xx.h>

namespace board {

namespace {

bool g_from_hse = false;

// Spins until (reg & mask) == want, for at most `loops` reads. Returns false on the timeout.
bool wait_bits(const volatile std::uint32_t& reg, std::uint32_t mask, std::uint32_t want,
               std::uint32_t loops) noexcept {
    for (std::uint32_t i = 0; i < loops; ++i) {
        if ((reg & mask) == want) {
            return true;
        }
    }
    return false;
}

} // namespace

void init() noexcept {
    // The power regulator's highest setting, needed above 84 MHz. It can only be chosen while the
    // PLL is off, and takes effect when the PLL starts.
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR = (PWR->CR & ~PWR_CR_VOS) | (0b11U << PWR_CR_VOS_Pos);

    // The ST-Link drives an 8 MHz clock into the HSE pin, so "bypass" (no crystal to drive), set
    // before the HSE is turned on. If no clock shows up, carry on from the internal oscillator.
    RCC->CR |= RCC_CR_HSEBYP;
    RCC->CR |= RCC_CR_HSEON;
    g_from_hse = wait_bits(RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY, 100'000);
    if (!g_from_hse) {
        RCC->CR &= ~RCC_CR_HSEON;
        RCC->CR &= ~RCC_CR_HSEBYP;
    }

    // The PLL: 2 MHz in from either source (8 / 4 or 16 / 8), x 100, / 2. Q feeds only USB and the
    // SD card port (SDIO), neither of which we use, but must be at least 2. The register's other
    // bits keep their reset values.
    const std::uint32_t m = g_from_hse ? 4U : 8U;
    constexpr std::uint32_t kPllFields = RCC_PLLCFGR_PLLM | RCC_PLLCFGR_PLLN | RCC_PLLCFGR_PLLP |
                                         RCC_PLLCFGR_PLLQ | RCC_PLLCFGR_PLLSRC;
    RCC->PLLCFGR = (RCC->PLLCFGR & ~kPllFields) | (m << RCC_PLLCFGR_PLLM_Pos) |
                   (100U << RCC_PLLCFGR_PLLN_Pos) | (0U << RCC_PLLCFGR_PLLP_Pos) /* 0 is "/ 2" */ |
                   (4U << RCC_PLLCFGR_PLLQ_Pos) |
                   (g_from_hse ? RCC_PLLCFGR_PLLSRC_HSE : RCC_PLLCFGR_PLLSRC_HSI);
    RCC->CR |= RCC_CR_PLLON;
    if (wait_bits(RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY, 1'000'000)) {
        // The flash first: 3 wait states, with the prefetch and both caches on.
        FLASH->ACR = FLASH_ACR_LATENCY_3WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
        (void)wait_bits(FLASH->ACR, FLASH_ACR_LATENCY, FLASH_ACR_LATENCY_3WS, 1000);

        // Then the buses' dividers, while the clock is still slow: AHB / 1, APB1 / 2, APB2 / 1.
        RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2)) |
                    RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1;

        // And only then the switch to the PLL.
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
        (void)wait_bits(RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL, 1'000'000);
    }

    // Works out SystemCoreClock from the registers, whatever happened above. The drivers set
    // their baud rates and timers from it.
    SystemCoreClockUpdate();
}

bool clock_from_hse() noexcept {
    return g_from_hse;
}

} // namespace board
