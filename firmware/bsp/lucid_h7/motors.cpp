// The Lucid H7's motor outputs: so far only what the fault handler needs, stop_now(). The rest
// (two timers, two DMA bursts) is step 5 of the plan (docs/firmware/5-lucid-h7.md).
//
// Motors 1 and 2 are TIM3's channels 3 and 4 (PB0, PB1); motors 3 and 4 are TIM5's channels 1 and
// 2 (PA0, PA1).

#include "hal/motors.hpp"

#include "board.hpp"
#include "hal/gpio.hpp"

#include <stm32h7xx.h>

namespace hal {

void Motors::stop_now() noexcept {
    // The pins first: plain outputs held low, which nothing a timer or the DMA does can reach.
    // Stopping the timers alone isn't enough: stopped in the middle of a pulse, one holds its
    // line high.
    for (const Pin& pin : board::kMotorPins) {
        gpio_output(pin, false);
    }
    // Then both timers. Until init() exists their clocks are off, and the chip ignores a write
    // to a peripheral whose clock is off. When init() starts DMA streams, stop them here too.
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM5->CR1 &= ~TIM_CR1_CEN;
}

} // namespace hal
