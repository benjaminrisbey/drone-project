// The F411's SPI1 to SPI5 as masters, one byte at a time, waiting on the flags.

#include "hal/spi.hpp"

#include "chip/stm32f4/clocks.hpp"

#include <stm32f4xx.h>

namespace hal {

namespace {

SPI_TypeDef* regs(std::uintptr_t base) noexcept {
    return reinterpret_cast<SPI_TypeDef*>(base);
}

// Spins until `done`, giving up after 10 000 tries: about a millisecond in a release build, 5 ms
// in a debug one (measured on the Nucleo). Returns false on the timeout. A byte takes at most
// 41 us even at the slowest divider, so only a bus that's switched off or set up wrong gives up.
template <typename Done> bool wait_for(Done done) noexcept {
    for (std::uint32_t i = 0; i < 10'000U; ++i) {
        if (done()) {
            return true;
        }
    }
    return false;
}

} // namespace

bool SpiBus::init(const SpiConfig& cfg) noexcept {
    bool apb2 = false;
    switch (cfg.index) {
    case 1:
        RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
        regs_ = SPI1_BASE;
        apb2 = true;
        break;
    case 2:
        RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
        regs_ = SPI2_BASE;
        break;
    case 3:
        RCC->APB1ENR |= RCC_APB1ENR_SPI3EN;
        regs_ = SPI3_BASE;
        break;
    case 4:
        RCC->APB2ENR |= RCC_APB2ENR_SPI4EN;
        regs_ = SPI4_BASE;
        apb2 = true;
        break;
    case 5:
        RCC->APB2ENR |= RCC_APB2ENR_SPI5EN;
        regs_ = SPI5_BASE;
        apb2 = true;
        break;
    default:
        return false;
    }
    // Read the register just written back: the clock needs a moment before the SPI is usable.
    (void)(apb2 ? RCC->APB2ENR : RCC->APB1ENR);
    kernel_hz_ = chip::apb_hz(apb2);

    // SCK pulled up: in mode 3 the clock idles high, and RM0383 (20.3.1) asks for a pull to that
    // level. MISO pulled up too, so a bus with nothing on it reads 0xFF rather than noise.
    gpio_alternate(cfg.sck, cfg.af, Pull::Up);
    gpio_alternate(cfg.miso, cfg.af, Pull::Up);
    gpio_alternate(cfg.mosi, cfg.af);

    SPI_TypeDef* spi = regs(regs_);
    spi->CR1 = 0;
    spi->CR2 = 0;
    // Master, mode 3, 8 bits, MSB first, chip-select handled by us (software NSS held high).
    spi->CR1 = SPI_CR1_MSTR | SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_SSM | SPI_CR1_SSI |
               (0b111U << SPI_CR1_BR_Pos);
    spi->CR1 |= SPI_CR1_SPE;
    return true;
}

void SpiBus::set_clock(std::uint32_t max_hz) noexcept {
    // BR picks a divider of 2^(BR+1): 2, 4, ... 256.
    std::uint32_t br = 0;
    while (br < 7U && (kernel_hz_ >> (br + 1U)) > max_hz) {
        ++br;
    }
    SPI_TypeDef* spi = regs(regs_);
    const std::uint32_t cr1 = (spi->CR1 & ~SPI_CR1_BR) | (br << SPI_CR1_BR_Pos);
    if (cr1 != spi->CR1) {
        spi->CR1 = cr1 & ~SPI_CR1_SPE; // the divider may only change while the bus is off
        spi->CR1 = cr1 | SPI_CR1_SPE;
    }
}

bool SpiBus::transfer(std::span<const std::uint8_t> tx, std::span<std::uint8_t> rx) noexcept {
    SPI_TypeDef* spi = regs(regs_);
    const std::size_t count = tx.size() < rx.size() ? tx.size() : rx.size();
    for (std::size_t i = 0; i < count; ++i) {
        if (!wait_for([spi] { return (spi->SR & SPI_SR_TXE) != 0; })) {
            return false;
        }
        spi->DR = tx[i];
        if (!wait_for([spi] { return (spi->SR & SPI_SR_RXNE) != 0; })) {
            return false;
        }
        rx[i] = static_cast<std::uint8_t>(spi->DR);
    }
    return wait_for([spi] { return (spi->SR & SPI_SR_BSY) == 0; });
}

} // namespace hal
