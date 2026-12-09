// The bus clocks the STM32F4's peripherals run from, read back from the RCC's registers so the
// drivers stay right whatever clock set-up the board chose.
#pragma once

#include <stm32f4xx.h>

#include <cstdint>

namespace chip {

// AHB divided by APB1's or APB2's prescaler.
inline std::uint32_t apb_hz(bool apb2) noexcept {
    // PPREx: 0xx means /1, 100 /2, 101 /4, 110 /8, 111 /16.
    const std::uint32_t ppre = apb2 ? ((RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos)
                                    : ((RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos);
    const std::uint32_t shift = (ppre & 0x4U) != 0 ? (ppre & 0x3U) + 1U : 0U;
    return SystemCoreClock >> shift;
}

// Timers on a divided APB bus run at twice its clock.
inline std::uint32_t timer_hz(bool apb2) noexcept {
    const std::uint32_t bus = apb_hz(apb2);
    return bus == SystemCoreClock ? bus : 2U * bus;
}

} // namespace chip
