// The bus clocks the STM32H7's peripherals run from, read back from the RCC's registers so the
// drivers stay right whatever clock set-up the board chose (RM0433, chapter 8).
//
// The H7 has one more divider than the F4. The CPU's clock (SystemCoreClock) is divided once for
// the AHB and AXI buses (HCLK, which ST's code keeps in SystemD2Clock), and HCLK again for each
// APB bus.
#pragma once

#include <stm32h7xx.h>

#include <algorithm>
#include <cstdint>

namespace chip {

inline std::uint32_t hclk_hz() noexcept {
    return SystemD2Clock;
}

// HCLK divided by APB1's or APB2's prescaler: the buses in domain 2, where the serial ports, SPI
// and the timers are.
inline std::uint32_t apb_hz(bool apb2) noexcept {
    // D2PPREx: 0xx means /1, 100 /2, 101 /4, 110 /8, 111 /16.
    const std::uint32_t field = apb2 ? RCC_D2CFGR_D2PPRE2 : RCC_D2CFGR_D2PPRE1;
    const std::uint32_t position = apb2 ? RCC_D2CFGR_D2PPRE2_Pos : RCC_D2CFGR_D2PPRE1_Pos;
    const std::uint32_t ppre = (RCC->D2CFGR & field) >> position;
    const std::uint32_t shift = (ppre & 0x4U) != 0 ? (ppre & 0x3U) + 1U : 0U;
    return hclk_hz() >> shift;
}

// The chip's two internal oscillators (RM0433, 8.5.2).
inline constexpr std::uint32_t kHsiHz = 64'000'000;
inline constexpr std::uint32_t kCsiHz = 4'000'000;

// PLL1's Q output: the clock SPI1 to SPI3 run from, unless RCC_D2CCIP1R has been changed from
// its reset value. 0 if the PLL isn't running or the output is switched off. Worked out as the
// PLL makes it: the input divided by M, times N, divided by Q (the fractional part is unused).
inline std::uint32_t pll1_q_hz() noexcept {
    if ((RCC->CR & RCC_CR_PLL1RDY) == 0 || (RCC->PLLCFGR & RCC_PLLCFGR_DIVQ1EN) == 0) {
        return 0;
    }
    std::uint64_t input = 0;
    switch (RCC->PLLCKSELR & RCC_PLLCKSELR_PLLSRC) {
    case RCC_PLLCKSELR_PLLSRC_HSE:
        input = HSE_VALUE;
        break;
    case RCC_PLLCKSELR_PLLSRC_HSI:
        // The internal oscillator has a divider of its own: 1, 2, 4 or 8.
        input = kHsiHz >> ((RCC->CR & RCC_CR_HSIDIV) >> RCC_CR_HSIDIV_Pos);
        break;
    case RCC_PLLCKSELR_PLLSRC_CSI:
        input = kCsiHz;
        break;
    default:
        return 0;
    }
    const std::uint32_t m = (RCC->PLLCKSELR & RCC_PLLCKSELR_DIVM1) >> RCC_PLLCKSELR_DIVM1_Pos;
    if (m == 0) {
        return 0; // "prescaler off"
    }
    // N and Q are held as their value less one.
    const std::uint32_t n = ((RCC->PLL1DIVR & RCC_PLL1DIVR_N1) >> RCC_PLL1DIVR_N1_Pos) + 1U;
    const std::uint32_t q = ((RCC->PLL1DIVR & RCC_PLL1DIVR_Q1) >> RCC_PLL1DIVR_Q1_Pos) + 1U;
    return static_cast<std::uint32_t>(input * n / m / q);
}

// Timers run at twice their APB bus's clock, or four times it with RCC_CFGR's TIMPRE bit set,
// but never faster than HCLK (RM0433, table 56).
inline std::uint32_t timer_hz(bool apb2) noexcept {
    const std::uint32_t multiplier = (RCC->CFGR & RCC_CFGR_TIMPRE) != 0 ? 4U : 2U;
    return std::min(hclk_hz(), multiplier * apb_hz(apb2));
}

} // namespace chip
