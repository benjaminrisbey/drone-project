// The H743's SPI1 to SPI5 as masters, one byte at a time, waiting on the flags.
//
// The H7's SPI (RM0433, chapter 50) has FIFOs, and a transfer has to be started as well as
// enabled. Enabled (SPE), started (CSTART) and given no length (TSIZE 0), the bus clocks whenever
// there is a byte in its transmit FIFO and stops when there isn't: so a byte goes out when it is
// written, and the byte that came in with it is there when RXP says so.
//
// The data registers are 32 bits wide and must be read and written as single bytes: a 32-bit
// write queues four.

#include "hal/spi.hpp"

#include "chip/stm32h7/clocks.hpp"

#include <algorithm>
#include <array>
#include <stm32h7xx.h>

namespace hal {

namespace {

SPI_TypeDef* regs(std::uintptr_t base) noexcept {
    return reinterpret_cast<SPI_TypeDef*>(base);
}

// Spins until `done`, giving up after 40 000 tries. Each try reads a register over the APB bus,
// which takes 8 CPU cycles or more, so that is 0.8 ms at least. Returns false on the timeout. A
// byte takes at most 21 us even at the slowest divider, so only a bus that's switched off or set up
// wrong gives up.
template <typename Done> bool wait_for(Done done) noexcept {
    for (std::uint32_t i = 0; i < 40'000U; ++i) {
        if (done()) {
            return true;
        }
    }
    return false;
}

// After a transfer that gave up: whatever it left in the FIFOs thrown away, and the bus ready to
// start again. Without this, a byte left in the receive FIFO would be read as the first byte of
// the next transfer, and every transfer after it would be shifted by one.
//
// RM0433 (chapter 50, "Disabling the SPI"): a master given no transfer length is first asked to
// suspend (CSUSP), so that it stops between frames rather than in the middle of one, and then
// switched off. Switching it off (SPE) empties both FIFOs and clears CSTART. If the suspend never
// comes, the bus is switched off all the same: it is already broken.
void flush(SPI_TypeDef* spi) noexcept {
    spi->CR1 |= SPI_CR1_CSUSP;
    (void)wait_for([spi] { return (spi->SR & SPI_SR_SUSP) != 0; });
    spi->CR1 &= ~SPI_CR1_SPE;
    spi->IFCR = SPI_IFCR_SUSPC | SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_UDRC | SPI_IFCR_OVRC |
                SPI_IFCR_MODFC | SPI_IFCR_TIFREC | SPI_IFCR_CRCEC | SPI_IFCR_TSERFC;
    spi->CR1 |= SPI_CR1_SPE;
}

} // namespace

bool SpiBus::init(const SpiConfig& cfg) noexcept {
    // SPI1 to SPI3 are clocked by PLL1's Q output, SPI4 and SPI5 by their bus, APB2: what
    // RCC_D2CCIP1R selects after reset, which nothing here changes. SPI6, on another bus again,
    // is left out: nothing on the board uses it.
    struct Bus {
        std::uintptr_t base;
        std::uint32_t enable;
        bool apb2;
        bool from_pll;
    };
    constexpr std::array<Bus, 6> kBuses{{
        {},
        {SPI1_BASE, RCC_APB2ENR_SPI1EN, true, true},
        {SPI2_BASE, RCC_APB1LENR_SPI2EN, false, true},
        {SPI3_BASE, RCC_APB1LENR_SPI3EN, false, true},
        {SPI4_BASE, RCC_APB2ENR_SPI4EN, true, false},
        {SPI5_BASE, RCC_APB2ENR_SPI5EN, true, false},
    }};
    if (cfg.index == 0 || cfg.index >= kBuses.size()) {
        return false;
    }
    const Bus& bus = kBuses[cfg.index];
    if ((RCC->D2CCIP1R & (RCC_D2CCIP1R_SPI123SEL | RCC_D2CCIP1R_SPI45SEL)) != 0) {
        return false; // someone chose other clocks: the sums below would be wrong
    }
    kernel_hz_ = bus.from_pll ? chip::pll1_q_hz() : chip::apb_hz(true);
    if (kernel_hz_ == 0) {
        return false; // the PLL isn't running, so the bus has no clock
    }

    // Read the register just written back: the clock needs a moment before the SPI is usable.
    if (bus.apb2) {
        RCC->APB2ENR |= bus.enable;
        (void)RCC->APB2ENR;
    } else {
        RCC->APB1LENR |= bus.enable;
        (void)RCC->APB1LENR;
    }
    regs_ = bus.base;

    // The bus first, its pins after: once it is a master in mode 3 that keeps hold of its pins
    // (AFCNTR), the clock line is high from the moment the pin becomes the bus's.
    SPI_TypeDef* spi = regs(regs_);
    // Off. SSI: we handle chip-selects ourselves (SSM below), and a master must then be told its
    // own select input is high, or it takes itself for a slave that has been selected.
    spi->CR1 = SPI_CR1_SSI;
    spi->CR2 = 0; // no transfer length: the clock runs while there is a byte to send
    // 8-bit frames, "a byte has arrived" after each one, and the slowest clock (MBR 7: / 256).
    spi->CFG1 = (spi->CFG1 & ~(SPI_CFG1_DSIZE | SPI_CFG1_FTHLV | SPI_CFG1_MBR)) |
                (7U << SPI_CFG1_DSIZE_Pos) | (0b111U << SPI_CFG1_MBR_Pos);
    // Master, mode 3, MSB first.
    spi->CFG2 = SPI_CFG2_MASTER | SPI_CFG2_CPOL | SPI_CFG2_CPHA | SPI_CFG2_SSM | SPI_CFG2_AFCNTR;

    // SCK pulled up: in mode 3 the clock idles high. MISO pulled up too, so a bus with nothing
    // on it reads 0xFF rather than noise.
    gpio_alternate(cfg.sck, cfg.af, Pull::Up);
    gpio_alternate(cfg.miso, cfg.af, Pull::Up);
    gpio_alternate(cfg.mosi, cfg.af);

    spi->CR1 |= SPI_CR1_SPE;
    return true;
}

void SpiBus::set_clock(std::uint32_t max_hz) noexcept {
    // MBR picks a divider of 2^(MBR+1): 2, 4, ... 256.
    std::uint32_t mbr = 0;
    while (mbr < 7U && (kernel_hz_ >> (mbr + 1U)) > max_hz) {
        ++mbr;
    }
    SPI_TypeDef* spi = regs(regs_);
    const std::uint32_t cfg1 = (spi->CFG1 & ~SPI_CFG1_MBR) | (mbr << SPI_CFG1_MBR_Pos);
    if (cfg1 != spi->CFG1) {
        spi->CR1 &= ~SPI_CR1_SPE; // the divider may only change while the bus is off
        spi->CFG1 = cfg1;
        spi->CR1 |= SPI_CR1_SPE;
    }
}

bool SpiBus::transfer(std::span<const std::uint8_t> tx, std::span<std::uint8_t> rx) noexcept {
    SPI_TypeDef* spi = regs(regs_);
    auto* send = reinterpret_cast<volatile std::uint8_t*>(&spi->TXDR);
    auto* received = reinterpret_cast<volatile std::uint8_t*>(&spi->RXDR);
    spi->CR1 |= SPI_CR1_CSTART; // stays set: switching the bus off (set_clock, flush) clears it

    const std::size_t count = std::min(tx.size(), rx.size());
    for (std::size_t i = 0; i < count; ++i) {
        if (!wait_for([spi] { return (spi->SR & SPI_SR_TXP) != 0; })) {
            flush(spi);
            return false;
        }
        *send = tx[i];
        if (!wait_for([spi] { return (spi->SR & SPI_SR_RXP) != 0; })) {
            flush(spi);
            return false;
        }
        rx[i] = *received;
    }
    // Everything sent and the clock back at rest, before the caller lets go of the chip-select.
    if (!wait_for([spi] { return (spi->SR & SPI_SR_TXC) != 0; })) {
        flush(spi);
        return false;
    }
    return true;
}

} // namespace hal
