// Time on the STM32H7. TIM2, one of the H743's two 32-bit timers, counts microseconds in
// hardware. (The other, TIM5, is what the F4 uses, and on the Lucid it drives two of the motors.)
// SysTick interrupts every millisecond, and its handler brings the millisecond count up to date
// from TIM2: so the two can't drift apart, and milliseconds aren't lost when the handler can't
// run for a while.

#include "hal/time.hpp"

#include "chip/stm32h7/clocks.hpp"

#include <stm32h7xx.h>

namespace {

volatile std::uint32_t g_millis = 0;
// TIM2's count at the last whole millisecond that g_millis has counted.
std::uint32_t g_counted_us = 0;
volatile hal::TickCallback g_tick_callback = nullptr;

} // namespace

extern "C" void SysTick_Handler() {
    // Usually 1 ms has gone by since the last tick; after a stall, many. Unsigned subtraction
    // keeps this right when TIM2 wraps, every 71 minutes.
    const std::uint32_t elapsed_ms = (TIM2->CNT - g_counted_us) / 1000U;
    g_counted_us += elapsed_ms * 1000U;
    g_millis = g_millis + elapsed_ms;

    const hal::TickCallback callback = g_tick_callback;
    if (callback != nullptr) {
        callback();
    }
}

namespace hal {

void time_init() noexcept {
    RCC->APB1LENR |= RCC_APB1LENR_TIM2EN;
    (void)RCC->APB1LENR;
    TIM2->CR1 = 0;
    TIM2->PSC = (chip::timer_hz(false) / 1'000'000U) - 1U; // count at 1 MHz
    TIM2->ARR = 0xFFFFFFFFU;
    TIM2->EGR = TIM_EGR_UG; // load the prescaler now rather than at the first wrap
    TIM2->CNT = 0;
    TIM2->CR1 = TIM_CR1_CEN;

    // Count from half a millisecond back, so each tick finds about 1500 us to count 1000 of, and
    // a tick that is a few microseconds early or late still counts exactly one millisecond.
    g_counted_us = TIM2->CNT - 500U;
    SysTick_Config(SystemCoreClock / 1000U);
    NVIC_SetPriority(SysTick_IRQn, 6);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; // the trace unit holds the cycle counter
    // The Cortex-M7 keeps the trace unit's registers locked against writes until it is given this
    // key, unless a debugger has unlocked them already. The M4 has no such lock.
    DWT->LAR = 0xC5ACCE55U;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

std::uint32_t millis() noexcept {
    return g_millis; // a 32-bit read is atomic on Cortex-M
}

std::uint32_t micros() noexcept {
    return TIM2->CNT;
}

std::uint32_t cycles() noexcept {
    return DWT->CYCCNT;
}

std::uint32_t cpu_hz() noexcept {
    return SystemCoreClock;
}

void delay_us(std::uint32_t us) noexcept {
    const std::uint32_t start = micros();
    while (micros() - start < us) {
    }
}

void delay_ms(std::uint32_t ms) noexcept {
    for (std::uint32_t i = 0; i < ms; ++i) {
        delay_us(1000);
    }
}

void set_tick_callback(TickCallback callback) noexcept {
    g_tick_callback = callback;
}

} // namespace hal
