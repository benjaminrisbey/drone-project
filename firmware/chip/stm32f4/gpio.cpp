// The STM32F4's GPIO ports (RM0383, chapter 8). Each pin has two bits in MODER (input, output,
// alternate function, analog), two in PUPDR (pull-up or pull-down), two in OSPEEDR (how fast its
// edges are), one in OTYPER (push-pull or open-drain) and four in AFR (which peripheral gets it).

#include "hal/gpio.hpp"

#include <stm32f4xx.h>

namespace hal {

namespace {

// MODER's values.
constexpr std::uint32_t kModeInput = 0b00;
constexpr std::uint32_t kModeOutput = 0b01;
constexpr std::uint32_t kModeAlternate = 0b10;
constexpr std::uint32_t kModeAnalog = 0b11;

// The ports' registers sit 0x400 apart, starting at GPIOA.
GPIO_TypeDef* regs(Port port) noexcept {
    return reinterpret_cast<GPIO_TypeDef*>(GPIOA_BASE +
                                           (static_cast<std::uint32_t>(port) * 0x400U));
}

// Turns the port's clock on: a peripheral ignores its registers until its clock runs. The ports'
// enable bits are bits 0, 1, 2... of AHB1ENR, in the same order as the ports.
GPIO_TypeDef* clocked_regs(Port port) noexcept {
    RCC->AHB1ENR |= (1U << static_cast<std::uint32_t>(port));
    (void)RCC->AHB1ENR; // read back: the clock needs a moment before the port is usable
    return regs(port);
}

// Replaces the two bits for `pin` in a register that has two bits per pin.
void set_field2(volatile std::uint32_t& reg, std::uint8_t pin, std::uint32_t value) noexcept {
    const std::uint32_t shift = 2U * pin;
    reg = (reg & ~(0b11U << shift)) | (value << shift);
}

} // namespace

void gpio_output(Pin pin, bool high) noexcept {
    GPIO_TypeDef* gpio = clocked_regs(pin.port);
    gpio_write(pin, high); // set the level first, so the pin doesn't start at the wrong one
    gpio->OTYPER &= ~(1U << pin.number);         // push-pull
    set_field2(gpio->OSPEEDR, pin.number, 0b10); // fast
    set_field2(gpio->PUPDR, pin.number, static_cast<std::uint32_t>(Pull::None));
    set_field2(gpio->MODER, pin.number, kModeOutput);
}

void gpio_input(Pin pin, Pull pull) noexcept {
    GPIO_TypeDef* gpio = clocked_regs(pin.port);
    set_field2(gpio->PUPDR, pin.number, static_cast<std::uint32_t>(pull));
    set_field2(gpio->MODER, pin.number, kModeInput);
}

void gpio_alternate(Pin pin, std::uint8_t af, Pull pull) noexcept {
    GPIO_TypeDef* gpio = clocked_regs(pin.port);
    // Four bits of alternate function per pin: pins 0-7 in AFR[0], 8-15 in AFR[1].
    const std::uint32_t reg = pin.number / 8U;
    const std::uint32_t shift = 4U * (pin.number % 8U);
    gpio->AFR[reg] =
        (gpio->AFR[reg] & ~(0xFU << shift)) | (static_cast<std::uint32_t>(af) << shift);
    gpio->OTYPER &= ~(1U << pin.number);         // push-pull
    set_field2(gpio->OSPEEDR, pin.number, 0b11); // very fast: SPI and DShot edges
    set_field2(gpio->PUPDR, pin.number, static_cast<std::uint32_t>(pull));
    set_field2(gpio->MODER, pin.number, kModeAlternate);
}

void gpio_analog(Pin pin) noexcept {
    GPIO_TypeDef* gpio = clocked_regs(pin.port);
    set_field2(gpio->PUPDR, pin.number, static_cast<std::uint32_t>(Pull::None));
    set_field2(gpio->MODER, pin.number, kModeAnalog);
}

void gpio_write(Pin pin, bool high) noexcept {
    // BSRR's low half sets pins and its high half resets them, in one write: unlike reading ODR,
    // changing a bit and writing it back, it can't undo what an interrupt did to another pin of
    // the port in between.
    regs(pin.port)->BSRR = high ? (1U << pin.number) : (1U << (pin.number + 16U));
}

void gpio_toggle(Pin pin) noexcept {
    gpio_write(pin, (regs(pin.port)->ODR & (1U << pin.number)) == 0);
}

bool gpio_read(Pin pin) noexcept {
    return (regs(pin.port)->IDR & (1U << pin.number)) != 0;
}

} // namespace hal
