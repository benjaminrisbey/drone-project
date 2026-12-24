// The Lucid H7's start-up: the pins that can't wait, then the clocks (RM0433, chapter 6, "Power
// control", and chapter 8, "Reset and clock control"). The working behind each number is in
// research-notes.md, section 8.
//
// After reset the chip runs from its internal 64 MHz oscillator (HSI). ST's start-up code has
// already chosen the power supply, the chip's own regulator (USE_PWR_LDO_SUPPLY in board.cmake):
// the H743 allows no writes to RAM before that. This starts the PLL and switches to it:
//
//   input 8 MHz (HSE) / M 4 = 2 MHz -> x N 400 = 800 MHz -> / P 2 = 400 MHz system clock
//
// The CPU runs at 400 MHz, which every H743 allows (newer ones, "revision V", allow 480). The
// buses run at half that or less, their limit: AHB and AXI at 200 MHz, all four APBs at 100 MHz.
// The timers get 200 MHz. The PLL's Q output, 100 MHz, is the clock SPI1 to SPI3 use. At 200 MHz
// the flash needs 2 wait states, set before switching up.
//
// The instruction cache is switched on last, once the clocks are set. Without it every
// instruction is fetched from flash, which at this speed takes three bus cycles a read: the
// cache keeps the code that is running (16 KiB of it) where the CPU has it at once. It holds
// only code, read from flash, so nothing has to be kept in step with it: no DMA reads or writes
// what it holds, and the one part of flash the firmware writes, the settings' sector, has no
// code in it. A restart switches it off again, which is how the jump to the chip's loader, at
// the top of init(), finds it.
//
// The data cache goes on after it, and holds what the CPU reads from flash: the constants, and
// the numbers the compiler keeps beside the code. Nothing else of ours is in memory it caches.
// The variables and the stack are in DTCM, which no cache stands in front of. And the two
// places that change without the CPU writing them through the cache are first marked, with the
// memory protection unit, as never to be cached (keep_out_of_data_cache()):
//
//   - AXI SRAM, where the buffers are that a DMA stream or the card's controller reads and
//     writes (.dma_buffers in the linker script). Cached, the CPU would read what was there
//     before the card's data arrived, and the DMA would send what was there before the CPU
//     wrote.
//   - The settings' sector of flash, which a save erases and writes. Cached, the check after a
//     save would read the sector as it was.
//
// That is the whole plan: no driver cleans or empties the cache round a transfer, because no
// memory that needs it is ever in the cache. (Betaflight switches both caches on too, after
// setting up its regions, and leaves its AXI SRAM buffers cached, each user doing its own
// cache maintenance: memprot_stm32h7xx.c.)
//
// The settings' sector is kept out for a second reason. Flash is written by storing to its
// addresses, and the Cortex-M7 in this chip can lose a store to cached "write-through" memory
// (ST's errata sheet ES0392, 2.1.1; Arm's 1259864). With the sector never cached, no store goes
// to cached memory at all, however the chip's own map would cache flash.

#include "board.hpp"

#include <stm32h7xx.h>

extern "C" {
// From the linker script: the buffers DMA reads and writes, and the settings' flash sector.
extern std::uint8_t __dma_buffers_start[];
extern std::uint8_t __dma_buffers_end[];
extern const std::uint8_t __settings_start[];
extern const std::uint8_t __settings_end[];
}

namespace board {

namespace {

// The PLL's numbers. Its input must be 2 MHz after M, whichever oscillator feeds it.
constexpr std::uint32_t kPllInputHz = 2'000'000;
constexpr std::uint32_t kPllMHse = 4;  // 8 MHz crystal
constexpr std::uint32_t kPllMHsi = 32; // 64 MHz internal oscillator
constexpr std::uint32_t kPllN = 400;
constexpr std::uint32_t kPllP = 2; // the system clock
constexpr std::uint32_t kPllQ = 8; // SPI1 to SPI3, and the SD card port
constexpr std::uint32_t kPllR = 2; // unused, and switched off
static_assert(kPllInputHz * kPllN / kPllP == kCpuHz);

bool g_from_hse = false;

// Where the chip's built-in loader begins, in ROM: the address Betaflight, the firmware this
// board came with, jumps to on an H743 (SYSMEMBOOT_VECTOR_TABLE in its system_stm32h7xx.c).
constexpr std::uintptr_t kLoader = 0x1FF09800U;

// Set by restart_into_loader() and found by init() after the restart. In .noinit, which start-up
// leaves alone; after a power cut it holds whatever RAM powers up with, which is this value
// about once in four thousand million times. Volatile, so that it is written as one whole word,
// which is in RAM at once: the linker script's note on .noinit says why that matters.
[[gnu::section(".noinit")]] volatile std::uint32_t g_loader_request;
constexpr std::uint32_t kLoaderRequest = 0xB007104DU;

// Sets the stack pointer and jumps: how the CPU itself starts a program. Assembly, because C++
// can't change the stack it is standing on. The arguments arrive in r0 and r1.
[[gnu::naked, noreturn]] void start_program(std::uint32_t /*stack*/, std::uint32_t /*entry*/) {
    asm volatile("msr msp, r0\n"
                 "bx r1\n");
}

// The two stretches of memory the data cache must never hold (the top of this file). A region
// of the memory protection unit is a power of two in size and starts on a multiple of it: all
// of AXI SRAM, which holds nothing but .dma_buffers, and the settings' sector.
constexpr std::uintptr_t kAxiSram = 0x24000000U;
constexpr std::uint32_t kAxiSramBytes = 512U * 1024U;
constexpr std::uintptr_t kSettingsSector = 0x081E0000U;
constexpr std::uint32_t kSettingsSectorBytes = 128U * 1024U;
static_assert(kAxiSram % kAxiSramBytes == 0 && kSettingsSector % kSettingsSectorBytes == 0);

// Whether the linker put them where those regions are. If it didn't, the data cache stays off.
bool uncached_regions_cover_them() noexcept {
    const auto buffers = reinterpret_cast<std::uintptr_t>(__dma_buffers_start);
    const auto buffers_end = reinterpret_cast<std::uintptr_t>(__dma_buffers_end);
    const auto settings = reinterpret_cast<std::uintptr_t>(__settings_start);
    const auto settings_end = reinterpret_cast<std::uintptr_t>(__settings_end);
    return buffers >= kAxiSram && buffers_end <= kAxiSram + kAxiSramBytes &&
           settings == kSettingsSector && settings_end == kSettingsSector + kSettingsSectorBytes;
}

// One region of the memory protection unit: ordinary memory that is never cached, read and
// written as before, and never run as code.
void never_cached(std::uint32_t region, std::uintptr_t start, std::uint32_t size_field) noexcept {
    MPU->RNR = region;
    MPU->RBAR = start;
    MPU->RASR = ARM_MPU_RASR_EX(
        1U, ARM_MPU_AP_FULL,
        ARM_MPU_ACCESS_NORMAL(ARM_MPU_CACHEP_NOCACHE, ARM_MPU_CACHEP_NOCACHE, 0U), 0U, size_field);
}

// Marks them, and switches the unit on. Everywhere else keeps the chip's own map (PRIVDEFENA),
// and the regions hold in the fault handlers too (HFNMIENA), so that memory is the same kind
// of memory wherever it is read from. Which faults are raised, and how, is left as it was.
void keep_out_of_data_cache() noexcept {
    MPU->CTRL = 0;
    never_cached(0, kAxiSram, ARM_MPU_REGION_SIZE_512KB);
    never_cached(1, kSettingsSector, ARM_MPU_REGION_SIZE_128KB);
    MPU->CTRL = MPU_CTRL_PRIVDEFENA_Msk | MPU_CTRL_HFNMIENA_Msk | MPU_CTRL_ENABLE_Msk;
    __DSB();
    __ISB();
}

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

// The pins that must be at a known level before anything else happens.
void rest_pins() noexcept {
    // The beeper sounds when its pin is high, and PA15 has a pull-up after reset (it starts out
    // as a debug pin, JTDI, which SWD doesn't use).
    hal::gpio_output(kBeeper, false);

    // The motor outputs low: no signal, to DShot and PWM alike. After reset they are inputs with
    // nothing driving them, and they would stay that way until the motor driver takes them over,
    // which an ESC could mistake noise on for a signal. Held low as Motors::stop_now() holds them.
    for (const hal::Pin pin : kMotorPins) {
        hal::gpio_output(pin, false);
    }

    // Both IMUs' chip-selects high, so neither talks on its bus before its driver starts.
    hal::gpio_output(kImuCs, true);
    hal::gpio_output(kImu2Cs, true);

    // The chip-selects of chips we don't use, high too, but by their pull-ups rather than by
    // driving them: on the newer Lucids (V3 and OEM) one of these pins, PB12, is not a
    // chip-select but the output of the board's OSD processor, and two outputs mustn't fight.
    for (const hal::Pin pin : kUnusedChipSelects) {
        hal::gpio_input(pin, hal::Pull::Up);
    }

    // The 9 V supply the VTX runs from: off unless this pin is driven high.
    hal::gpio_output(kVtxPower, true);
}

} // namespace

void init() noexcept {
    // Asked for before the restart that began this run: hand over to the loader now, while the
    // chip is as the restart left it. The loader expects to start from reset.
    if (g_loader_request == kLoaderRequest) {
        g_loader_request = 0;
        const Loader rom = loader();
        if (rom.plausible()) {
            // Betaflight switches this clock on before the same jump, so this does too.
            RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
            start_program(rom.stack, rom.entry);
        }
    }

    // The loader starts a program it has just been sent by jumping to it, with its own clock
    // set-up and its USB port still running. A restart reaches this line with neither.
    if ((RCC->AHB1ENR & (RCC_AHB1ENR_USB1OTGHSEN | RCC_AHB1ENR_USB2OTGFSEN)) != 0) {
        NVIC_SystemReset();
    }

    rest_pins();

    // The regulator's highest setting short of the one only revision V has: "voltage scale 1",
    // needed above 300 MHz. It starts at scale 3. Without it the chip must stay as it is.
    // The flag that says it's ready was set at scale 3 too, and may not have dropped yet when it
    // is first read: so the register is read back once first, as ST's HAL does
    // (__HAL_PWR_VOLTAGESCALING_CONFIG: "delay after setting the voltage scaling").
    PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS) | PWR_D3CR_VOS_1 | PWR_D3CR_VOS_0;
    (void)PWR->D3CR;
    const bool voltage_ready = wait_bits(PWR->D3CR, PWR_D3CR_VOSRDY, PWR_D3CR_VOSRDY, 1'000'000);

    // The board's 8 MHz crystal. A crystal takes a few milliseconds to start; if it doesn't,
    // carry on from the internal oscillator.
    RCC->CR |= RCC_CR_HSEON;
    g_from_hse = wait_bits(RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY, 1'000'000);
    if (!g_from_hse) {
        RCC->CR &= ~RCC_CR_HSEON;
    }

    // PLL1: 2 MHz in from either source, x 400, then / 2 for the system clock and / 8 for Q.
    // PLLCKSELR also holds the other two PLLs' M, which keep their reset values.
    RCC->PLLCKSELR = (RCC->PLLCKSELR & ~(RCC_PLLCKSELR_PLLSRC | RCC_PLLCKSELR_DIVM1)) |
                     ((g_from_hse ? kPllMHse : kPllMHsi) << RCC_PLLCKSELR_DIVM1_Pos) |
                     (g_from_hse ? RCC_PLLCKSELR_PLLSRC_HSE : RCC_PLLCKSELR_PLLSRC_HSI);
    // The input's range (PLL1RGE_1 is "2 to 4 MHz": ST's names for this field are its values 0
    // to 3, not its bits), the wide-range oscillator (VCOSEL 0), no fractional part, and outputs
    // P and Q on.
    constexpr std::uint32_t kPllConfigFields = RCC_PLLCFGR_PLL1RGE | RCC_PLLCFGR_PLL1VCOSEL |
                                               RCC_PLLCFGR_PLL1FRACEN | RCC_PLLCFGR_DIVP1EN |
                                               RCC_PLLCFGR_DIVQ1EN | RCC_PLLCFGR_DIVR1EN;
    RCC->PLLCFGR = (RCC->PLLCFGR & ~kPllConfigFields) | RCC_PLLCFGR_PLL1RGE_1 |
                   RCC_PLLCFGR_DIVP1EN | RCC_PLLCFGR_DIVQ1EN;
    // Each field holds its number less one.
    RCC->PLL1DIVR = ((kPllN - 1U) << RCC_PLL1DIVR_N1_Pos) | ((kPllP - 1U) << RCC_PLL1DIVR_P1_Pos) |
                    ((kPllQ - 1U) << RCC_PLL1DIVR_Q1_Pos) | ((kPllR - 1U) << RCC_PLL1DIVR_R1_Pos);
    RCC->CR |= RCC_CR_PLL1ON;
    const bool pll_ready = wait_bits(RCC->CR, RCC_CR_PLL1RDY, RCC_CR_PLL1RDY, 1'000'000);

    if (voltage_ready && pll_ready) {
        // The flash first: 2 wait states, and the matching "signal delay" (RM0433, table 17:
        // an AXI clock of 185 to 210 MHz at voltage scale 1).
        FLASH->ACR = (FLASH->ACR & ~(FLASH_ACR_LATENCY | FLASH_ACR_WRHIGHFREQ)) |
                     FLASH_ACR_LATENCY_2WS | FLASH_ACR_WRHIGHFREQ_1;
        (void)wait_bits(FLASH->ACR, FLASH_ACR_LATENCY | FLASH_ACR_WRHIGHFREQ,
                        FLASH_ACR_LATENCY_2WS | FLASH_ACR_WRHIGHFREQ_1, 1000);

        // Then the buses' dividers, while the clock is still slow: the CPU / 1, AHB and AXI / 2,
        // and each APB / 2 again (APB3 in D1CFGR, APB1 and APB2 in D2CFGR, APB4 in D3CFGR).
        RCC->D1CFGR = (RCC->D1CFGR & ~(RCC_D1CFGR_D1CPRE | RCC_D1CFGR_HPRE | RCC_D1CFGR_D1PPRE)) |
                      RCC_D1CFGR_D1CPRE_DIV1 | RCC_D1CFGR_HPRE_DIV2 | RCC_D1CFGR_D1PPRE_DIV2;
        RCC->D2CFGR = (RCC->D2CFGR & ~(RCC_D2CFGR_D2PPRE1 | RCC_D2CFGR_D2PPRE2)) |
                      RCC_D2CFGR_D2PPRE1_DIV2 | RCC_D2CFGR_D2PPRE2_DIV2;
        RCC->D3CFGR = (RCC->D3CFGR & ~RCC_D3CFGR_D3PPRE) | RCC_D3CFGR_D3PPRE_DIV2;

        // And only then the switch to the PLL.
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL1;
        (void)wait_bits(RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL1, 1'000'000);
    }

    // Works out SystemCoreClock (and SystemD2Clock, the buses' clock) from the registers,
    // whatever happened above. The drivers set their baud rates and timers from them.
    SystemCoreClockUpdate();

    // The instruction cache, emptied and then on (the top of this file says why it is safe).
    // Last, so that the waits above, which are counted in passes of a loop, take as long as
    // they always have.
    SCB_EnableICache();

    // Then the data cache, once what it mustn't hold is marked.
    if (uncached_regions_cover_them()) {
        keep_out_of_data_cache();
        SCB_EnableDCache();
    }
}

bool clock_from_hse() noexcept {
    return g_from_hse;
}

bool clock_as_designed() noexcept {
    return g_from_hse && SystemCoreClock == kCpuHz;
}

Loader loader() noexcept {
    const auto* words = reinterpret_cast<const std::uint32_t*>(kLoader);
    return {.stack = words[0], .entry = words[1]};
}

void restart_into_loader() noexcept {
    g_loader_request = kLoaderRequest;
    NVIC_SystemReset();
}

} // namespace board
