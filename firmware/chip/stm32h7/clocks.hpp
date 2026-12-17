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

// Timers run at twice their APB bus's clock, or four times it with RCC_CFGR's TIMPRE bit set,
// but never faster than HCLK (RM0433, table 56).
inline std::uint32_t timer_hz(bool apb2) noexcept {
    const std::uint32_t multiplier = (RCC->CFGR & RCC_CFGR_TIMPRE) != 0 ? 4U : 2U;
    return std::min(hclk_hz(), multiplier * apb_hz(apb2));
}

} // namespace chip
