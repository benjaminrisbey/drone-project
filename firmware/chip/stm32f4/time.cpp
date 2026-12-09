// Time on the STM32F4. TIM5, one of the F411's two 32-bit timers, counts microseconds in
// hardware. SysTick interrupts every millisecond, and its handler brings the millisecond count up
// to date from TIM5: so the two can't drift apart, and milliseconds aren't lost when the handler
// can't run for a while (the CPU stands still for a second while a flash sector is erased).

#include "hal/time.hpp"

#include "chip/stm32f4/clocks.hpp"

#include <stm32f4xx.h>

namespace {

volatile std::uint32_t g_millis = 0;
// TIM5's count at the last whole millisecond that g_millis has counted.
std::uint32_t g_counted_us = 0;
volatile hal::TickCallback g_tick_callback = nullptr;

} // namespace

extern "C" void SysTick_Handler() {
    // Usually 1 ms has gone by since the last tick; after a stall, many. Unsigned subtraction
    // keeps this right when TIM5 wraps, every 71 minutes.
    const std::uint32_t elapsed_ms = (TIM5->CNT - g_counted_us) / 1000U;
    g_counted_us += elapsed_ms * 1000U;
    g_millis = g_millis + elapsed_ms;

    const hal::TickCallback callback = g_tick_callback;
    if (callback != nullptr) {
        callback();
    }
}

namespace hal {

void time_init() noexcept {
    RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;
    (void)RCC->APB1ENR;
    TIM5->CR1 = 0;
    TIM5->PSC = (chip::timer_hz(false) / 1'000'000U) - 1U; // count at 1 MHz
    TIM5->ARR = 0xFFFFFFFFU;
    TIM5->EGR = TIM_EGR_UG; // load the prescaler now rather than at the first wrap
    TIM5->CNT = 0;
    TIM5->CR1 = TIM_CR1_CEN;

    // Count from half a millisecond back, so each tick finds about 1500 us to count 1000 of, and
    // a tick that is a few microseconds early or late still counts exactly one millisecond.
    g_counted_us = TIM5->CNT - 500U;
    SysTick_Config(SystemCoreClock / 1000U);
    NVIC_SetPriority(SysTick_IRQn, 6);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; // the trace unit holds the cycle counter
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

std::uint32_t millis() noexcept {
    return g_millis; // a 32-bit read is atomic on Cortex-M
}

std::uint32_t micros() noexcept {
    return TIM5->CNT;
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
