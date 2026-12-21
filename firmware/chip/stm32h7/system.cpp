// Pin interrupts (EXTI), the settings' flash sector, the watchdog and restarting, on the
// STM32H743.
//
// The H7's EXTI (RM0433, chapter 20): the sixteen pin lines are in the registers numbered 1, and
// the CPU's mask and pending registers sit apart from the edge selection.
//
// Its flash (RM0433, chapter 4):
//   - Two banks of eight 128 KiB sectors, each bank with a key, a control register and a status
//     register of its own. The program runs from bank 1, and the settings are the last sector
//     of bank 2. Only bank 2 is ever unlocked here, so nothing in this file can erase or write
//     the program. The option bytes have a third lock and key, which this file never touches.
//   - Bank 2 is erased and written while the CPU goes on running from bank 1. Interrupts are
//     served through a save. So a save is a row of small steps, none of which waits: start the
//     erase, see whether it is over, write a flash word, see whether that is over (FlashSave
//     below). The firmware's loop takes one each time round, and goes on with its other work
//     through the second or two the erase takes.
//   - It is written 256 bits at a time, a "flash word" of 32 bytes, and each flash word keeps an
//     error-correcting code of its own. A flash word can be written once after an erase: a
//     second write leaves bits and code that no longer match.
//   - A flash word whose bits and code disagree by more than one bit is not handed over. The
//     flash answers the read with a bus error (RM0433, 4.7.7), which the CPU takes as a fault.
//     A save cut short by a power cut or a reset can leave such a word: the manual doesn't
//     promise the sector's contents then (4.3.14), and ST's AN5342 gives it as a way to make
//     one on purpose. The firmware reads the settings as it starts, so unguarded that would be
//     a board that faults at every start. So the sector is first read with that one fault
//     ignored (read_flash_word), and a sector with such a word counts as holding nothing. The
//     next save erases it, which mends it (4.3.10).
//
// Why the chip restarted is in RCC's reset status register, which the start-up reads and clears
// once (take_reset_cause).
//
// Its watchdog is IWDG1 (RM0433, chapter 45), counting down on the 32 kHz LSI oscillator, which
// starting it switches on. A system reset stops it, so the restart into the chip's loader
// (board.cpp) leaves the loader without one; and ST's loaders feed it anyway (AN2606).

#include "hal/system.hpp"

#include "hal/time.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <stm32h7xx.h>

extern "C" {
// From the linker script: the flash sector kept for the settings.
extern const std::uint8_t __settings_start[];
extern const std::uint8_t __settings_end[];
}

namespace {

std::array<hal::EdgeCallback, 16> g_exti_callbacks{}; // by line, which is the pin number

bool g_watchdog_running = false;

// The keys IWDG_KR takes (RM0433, 45.4.1).
constexpr std::uint32_t kWatchdogStart = 0xCCCCU;
constexpr std::uint32_t kWatchdogUnlock = 0x5555U;
constexpr std::uint32_t kWatchdogFeed = 0xAAAAU;
// The LSI's 32 kHz divided by 32 (PR 3): a count every millisecond, from a reload of 12 bits.
constexpr std::uint32_t kWatchdogDivideBy32 = 3;
constexpr std::uint32_t kWatchdogMostCounts = 0xFFF;

void serve_lines(std::uint32_t first, std::uint32_t last) noexcept {
    for (std::uint32_t line = first; line <= last; ++line) {
        const std::uint32_t bit = 1U << line;
        if ((EXTI->PR1 & bit) != 0) {
            EXTI->PR1 = bit; // writing 1 clears it
            if (g_exti_callbacks[line] != nullptr) {
                g_exti_callbacks[line]();
            }
        }
    }
}

IRQn_Type exti_irq(std::uint8_t line) noexcept {
    switch (line) {
    case 0:
        return EXTI0_IRQn;
    case 1:
        return EXTI1_IRQn;
    case 2:
        return EXTI2_IRQn;
    case 3:
        return EXTI3_IRQn;
    case 4:
        return EXTI4_IRQn;
    default:
        return line <= 9 ? EXTI9_5_IRQn : EXTI15_10_IRQn;
    }
}

// ---- The settings' sector -------------------------------------------------------------------

// The keys that unlock a bank's control register, written in this order (RM0433, 4.5.1).
constexpr std::uint32_t kKey1 = 0x45670123U;
constexpr std::uint32_t kKey2 = 0xCDEF89ABU;

constexpr std::size_t kFlashWordBytes = 32;
constexpr std::size_t kFlashWordWords = kFlashWordBytes / 4U;
using FlashWord = std::array<std::uint32_t, kFlashWordWords>;
constexpr FlashWord kErasedFlashWord{0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU,
                                     0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU};

// What can go wrong with an erase or a write.
constexpr std::uint32_t kWriteErrors =
    FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR | FLASH_SR_INCERR | FLASH_SR_OPERR;
constexpr std::uint32_t kClearAllFlags =
    FLASH_CCR_CLR_EOP | FLASH_CCR_CLR_WRPERR | FLASH_CCR_CLR_PGSERR | FLASH_CCR_CLR_STRBERR |
    FLASH_CCR_CLR_INCERR | FLASH_CCR_CLR_OPERR | FLASH_CCR_CLR_RDPERR | FLASH_CCR_CLR_RDSERR |
    FLASH_CCR_CLR_SNECCERR | FLASH_CCR_CLR_DBECCERR | FLASH_CCR_CLR_CRCEND | FLASH_CCR_CLR_CRCRDERR;

std::uintptr_t settings_start() noexcept {
    return reinterpret_cast<std::uintptr_t>(__settings_start);
}

std::size_t settings_size() noexcept {
    return static_cast<std::size_t>(__settings_end - __settings_start);
}

// True if the linker script's settings region is one whole sector of bank 2: the only thing
// this file will erase.
bool settings_are_a_bank2_sector() noexcept {
    const std::uintptr_t start = settings_start();
    return start >= FLASH_BANK2_BASE && start <= FLASH_END &&
           (start - FLASH_BANK2_BASE) % FLASH_SECTOR_SIZE == 0 &&
           settings_size() == FLASH_SECTOR_SIZE;
}

// Whether bank 2 has finished what it was given: nothing waiting (QW, the flag to go by on
// revision V of the chip, where BSY can come and go during a write: ST's AN5312), nothing
// running, and nothing left in the buffer a flash word is collected in.
bool bank2_idle() noexcept {
    return (FLASH->SR2 & (FLASH_SR_BSY | FLASH_SR_QW | FLASH_SR_WBNE)) == 0;
}

// Reads the flash word at `address` into `out`, and returns false if the flash refused any of
// it. Nothing is read from the sector any other way until this has passed for all of it.
//
// A refused read is a bus error. With FAULTMASK set and CCR's BFHFNMIGN bit on, the CPU notes a
// bus error on a load in its fault status register and goes on to the next instruction (Armv7-M
// Architecture Reference Manual, B3.2.8); with either off it is a hard fault. FAULTMASK also
// holds off every interrupt, for these eight loads. The flash raises a flag of its own as well,
// and either one counts.
[[gnu::noinline]] bool read_flash_word(std::uintptr_t address, FlashWord& out) noexcept {
    const auto* from = reinterpret_cast<const volatile std::uint32_t*>(address);
    const std::uint32_t faultmask = __get_FAULTMASK();
    __set_FAULTMASK(1);
    const std::uint32_t ccr = SCB->CCR;
    SCB->CCR = ccr | SCB_CCR_BFHFNMIGN_Msk;
    __DSB();
    __ISB();
    SCB->CFSR = SCB_CFSR_BUSFAULTSR_Msk; // writing 1s clears the bus fault's bits
    FLASH->CCR2 = FLASH_CCR_CLR_DBECCERR;

    for (std::size_t i = 0; i < out.size(); ++i) {
        out[i] = from[i];
    }
    __DSB();
    __ISB();

    const bool refused =
        (SCB->CFSR & SCB_CFSR_BUSFAULTSR_Msk) != 0 || (FLASH->SR2 & FLASH_SR_DBECCERR) != 0;
    SCB->CFSR = SCB_CFSR_BUSFAULTSR_Msk;
    FLASH->CCR2 = FLASH_CCR_CLR_DBECCERR;
    SCB->CCR = ccr;
    __DSB();
    __ISB();
    __set_FAULTMASK(faultmask);
    return !refused;
}

// True if every flash word of the settings' sector can be read. Takes 3 ms on the board (10 in
// the debug build), with interrupts held off for one flash word at a time.
bool settings_readable() noexcept {
    FlashWord word{};
    const std::uintptr_t start = settings_start();
    for (std::size_t offset = 0; offset < settings_size(); offset += kFlashWordBytes) {
        if (!read_flash_word(start + offset, word)) {
            return false;
        }
    }
    return true;
}

// The flash word that starts `offset` bytes into `bytes`, as it is to be written: low byte
// first, and 0xFF, as erased flash reads, wherever `bytes` has run out.
FlashWord flash_word_of(std::span<const std::uint8_t> bytes, std::size_t offset) noexcept {
    FlashWord word = kErasedFlashWord;
    for (std::size_t b = 0; b < kFlashWordBytes && offset + b < bytes.size(); ++b) {
        const std::uint32_t shift = 8U * static_cast<std::uint32_t>(b % 4U);
        word[b / 4U] &= ~(0xFFU << shift);
        word[b / 4U] |= static_cast<std::uint32_t>(bytes[offset + b]) << shift;
    }
    return word;
}

// A save under way: where it has got to, and what it is storing.
//
//   Starting        waiting for the flash to finish anything it was doing, then starting the
//                   erase
//   Erasing         waiting for the erase: 1.1 s, 2.2 s at most (the data sheet, DS12110, table
//                   140)
//   CheckingErased  reading the sector: every flash word must be all ones before it is written
//   Writing         writing the next flash word, or finishing if there are no more
//   WritingWord     waiting for that flash word
//   CheckingWritten reading the sector back: what was written, and erased flash after it
enum class Stage : std::uint8_t {
    Idle,
    Starting,
    Erasing,
    CheckingErased,
    Writing,
    WritingWord,
    CheckingWritten,
};

struct Save {
    Stage stage{Stage::Idle};
    std::span<const std::uint8_t> bytes;
    std::size_t offset{};     // how far through the sector the stage has got
    std::uint32_t since_ms{}; // when the wait it is in began
};
Save g_save;

// How long each wait may last before the save is given up. The erase's is twice the data
// sheet's longest; a flash word takes a fraction of a millisecond.
constexpr std::uint32_t kEraseMostMs = 5000;
constexpr std::uint32_t kWordMostMs = 100;
// Flash words read in one step of a check: 4096 of them take 3 ms (11 in the debug build), so
// this many take a tenth of a millisecond or so.
constexpr std::size_t kWordsAStep = 128;

std::uint32_t settings_sector() noexcept {
    return static_cast<std::uint32_t>((settings_start() - FLASH_BANK2_BASE) / FLASH_SECTOR_SIZE);
}

// Ends the save: the flash is told to do nothing more and is locked again, whatever happened.
hal::FlashSave end_save(bool ok) noexcept {
    FLASH->CR2 &= ~(FLASH_CR_SER | FLASH_CR_SNB | FLASH_CR_PG);
    FLASH->CR2 |= FLASH_CR_LOCK;
    g_save = Save{};
    return ok ? hal::FlashSave::Stored : hal::FlashSave::Failed;
}

// One step of a check: reads the next kWordsAStep flash words, each of which must be what
// `expected` says. True if they all were; `g_save.offset` moves past them.
template <typename Expected> bool check_step(Expected expected) noexcept {
    FlashWord found{};
    const std::uintptr_t start = settings_start();
    for (std::size_t i = 0; i < kWordsAStep && g_save.offset < settings_size(); ++i) {
        if (!read_flash_word(start + g_save.offset, found) || found != expected(g_save.offset)) {
            return false;
        }
        g_save.offset += kFlashWordBytes;
    }
    return true;
}

// The stages' steps. Each returns Busy to be called again, or how the save ended.
hal::FlashSave step_starting(std::uint32_t now_ms) noexcept {
    if (!bank2_idle()) {
        return now_ms - g_save.since_ms > kEraseMostMs ? end_save(false) : hal::FlashSave::Busy;
    }
    // Clear the flags an earlier failed write (or a debugger) left behind: only this save's own
    // errors may stop it, and two of them would block it.
    FLASH->CCR2 = kClearAllFlags;
    // Erase the sector (RM0433, 4.3.10): say which, then start. The register is written whole,
    // so that nothing else is set in it: not the bit that erases the whole bank, and not the
    // one that writes a flash word that is only part filled. PSIZE is how many bits are written
    // at once, here 32, as ST's own driver, Betaflight and ArduPilot all have it.
    FLASH->CR2 = FLASH_CR_SER | FLASH_CR_PSIZE_1 | (settings_sector() << FLASH_CR_SNB_Pos);
    FLASH->CR2 |= FLASH_CR_START;
    g_save.stage = Stage::Erasing;
    g_save.since_ms = now_ms;
    return hal::FlashSave::Busy;
}

hal::FlashSave step_erasing(std::uint32_t now_ms) noexcept {
    if (!bank2_idle()) {
        return now_ms - g_save.since_ms > kEraseMostMs ? end_save(false) : hal::FlashSave::Busy;
    }
    if ((FLASH->SR2 & kWriteErrors) != 0) {
        return end_save(false);
    }
    FLASH->CR2 &= ~(FLASH_CR_SER | FLASH_CR_SNB);
    g_save.stage = Stage::CheckingErased;
    g_save.offset = 0;
    return hal::FlashSave::Busy;
}

// Erased, by the flash's own account. Now by ours: a flash word that isn't all ones must not be
// written, because writing one twice is what leaves bits and code that don't match.
hal::FlashSave step_checking_erased() noexcept {
    if (!check_step([](std::size_t) { return kErasedFlashWord; })) {
        return end_save(false);
    }
    if (g_save.offset >= settings_size()) {
        FLASH->CR2 |= FLASH_CR_PG;
        g_save.stage = Stage::Writing;
        g_save.offset = 0;
    }
    return hal::FlashSave::Busy;
}

// A flash word at a time (RM0433, 4.3.9): eight 32-bit writes to the eight addresses in a row,
// and the flash writes the word when it has the eighth.
hal::FlashSave step_writing(std::uint32_t now_ms) noexcept {
    if (g_save.offset >= g_save.bytes.size()) {
        FLASH->CR2 &= ~FLASH_CR_PG;
        FLASH->CR2 |= FLASH_CR_LOCK;
        // If the data cache is ever turned on, it may hold the sector as it was.
        if ((SCB->CCR & SCB_CCR_DC_Msk) != 0) {
            SCB_InvalidateDCache_by_Addr(const_cast<std::uint8_t*>(__settings_start),
                                         static_cast<std::int32_t>(settings_size()));
        }
        g_save.stage = Stage::CheckingWritten;
        g_save.offset = 0;
        return hal::FlashSave::Busy;
    }
    const FlashWord word = flash_word_of(g_save.bytes, g_save.offset);
    auto* to = reinterpret_cast<volatile std::uint32_t*>(settings_start() + g_save.offset);
    __ISB();
    __DSB();
    for (std::size_t i = 0; i < word.size(); ++i) {
        to[i] = word[i];
    }
    __ISB();
    __DSB();
    g_save.stage = Stage::WritingWord;
    g_save.since_ms = now_ms;
    return hal::FlashSave::Busy;
}

hal::FlashSave step_writing_word(std::uint32_t now_ms) noexcept {
    if (!bank2_idle()) {
        return now_ms - g_save.since_ms > kWordMostMs ? end_save(false) : hal::FlashSave::Busy;
    }
    if ((FLASH->SR2 & kWriteErrors) != 0) {
        return end_save(false);
    }
    g_save.offset += kFlashWordBytes;
    g_save.stage = Stage::Writing;
    return hal::FlashSave::Busy;
}

// Read it all back: what was written, and that every other flash word reads as erased.
hal::FlashSave step_checking_written() noexcept {
    const auto bytes = g_save.bytes;
    if (!check_step([bytes](std::size_t offset) { return flash_word_of(bytes, offset); })) {
        return end_save(false);
    }
    return g_save.offset >= settings_size() ? end_save(true) : hal::FlashSave::Busy;
}

} // namespace

extern "C" void EXTI0_IRQHandler() {
    serve_lines(0, 0);
}
extern "C" void EXTI1_IRQHandler() {
    serve_lines(1, 1);
}
extern "C" void EXTI2_IRQHandler() {
    serve_lines(2, 2);
}
extern "C" void EXTI3_IRQHandler() {
    serve_lines(3, 3);
}
extern "C" void EXTI4_IRQHandler() {
    serve_lines(4, 4);
}
extern "C" void EXTI9_5_IRQHandler() {
    serve_lines(5, 9);
}
extern "C" void EXTI15_10_IRQHandler() {
    serve_lines(10, 15);
}

namespace hal {

bool exti_enable(Pin pin, bool rising, EdgeCallback callback, std::uint8_t priority) noexcept {
    const std::uint8_t line = pin.number;
    if (line >= g_exti_callbacks.size() || g_exti_callbacks[line] != nullptr) {
        return false;
    }
    gpio_input(pin, Pull::Down);
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    // Each line listens to one port's pin of that number: 4 bits per line in EXTICR[line / 4].
    const std::uint32_t reg = line / 4U;
    const std::uint32_t shift = 4U * (line % 4U);
    SYSCFG->EXTICR[reg] =
        (SYSCFG->EXTICR[reg] & ~(0xFU << shift)) | (static_cast<std::uint32_t>(pin.port) << shift);
    g_exti_callbacks[line] = callback;
    const std::uint32_t bit = 1U << line;
    if (rising) {
        EXTI->RTSR1 |= bit;
        EXTI->FTSR1 &= ~bit;
    } else {
        EXTI->FTSR1 |= bit;
        EXTI->RTSR1 &= ~bit;
    }
    EXTI->PR1 = bit;
    EXTI->IMR1 |= bit;
    const IRQn_Type irq = exti_irq(line);
    NVIC_SetPriority(irq, priority);
    NVIC_EnableIRQ(irq);
    return true;
}

std::span<const std::uint8_t> settings_flash() noexcept {
    if (!settings_readable()) {
        return {}; // see the top of the file
    }
    return {__settings_start, settings_size()};
}

bool settings_flash_begin(std::span<const std::uint8_t> bytes) noexcept {
    if (g_save.stage != Stage::Idle || !settings_are_a_bank2_sector() ||
        bytes.size() > settings_size()) {
        return false;
    }
    // Bank 2's lock, and only bank 2's. The two keys go in with nothing between them: any other
    // write to the bank's registers there, or a key given to a bank already unlocked, is a bus
    // error and leaves the bank locked until the next reset (RM0433, 4.5.1).
    if ((FLASH->CR2 & FLASH_CR_LOCK) != 0) {
        const CriticalSection together;
        FLASH->KEYR2 = kKey1;
        FLASH->KEYR2 = kKey2;
    }
    if ((FLASH->CR2 & FLASH_CR_LOCK) != 0) {
        return false;
    }
    g_save = Save{.stage = Stage::Starting, .bytes = bytes, .offset = 0, .since_ms = millis()};
    return true;
}

FlashSave settings_flash_step() noexcept {
    const std::uint32_t now_ms = millis();
    switch (g_save.stage) {
    case Stage::Idle:
        return FlashSave::Idle;
    case Stage::Starting:
        return step_starting(now_ms);
    case Stage::Erasing:
        return step_erasing(now_ms);
    case Stage::CheckingErased:
        return step_checking_erased();
    case Stage::Writing:
        return step_writing(now_ms);
    case Stage::WritingWord:
        return step_writing_word(now_ms);
    case Stage::CheckingWritten:
        return step_checking_written();
    }
    return end_save(false);
}

bool settings_flash_write(std::span<const std::uint8_t> bytes) noexcept {
    if (!settings_flash_begin(bytes)) {
        return false;
    }
    // Counted in tries as well as timed, so that it ends even with no timer running: some
    // tens of seconds at the most.
    constexpr std::uint32_t kTries = 2'000'000'000U;
    for (std::uint32_t i = 0; i < kTries; ++i) {
        const FlashSave state = settings_flash_step();
        if (state != FlashSave::Busy) {
            return state == FlashSave::Stored;
        }
    }
    (void)end_save(false);
    return false;
}

void watchdog_start(std::uint32_t timeout_ms) noexcept {
    // Stopped while a debugger holds the CPU, or every breakpoint would restart the chip.
    DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;

    IWDG1->KR = kWatchdogStart;
    IWDG1->KR = kWatchdogUnlock;
    IWDG1->PR = kWatchdogDivideBy32;
    IWDG1->RLR = std::clamp<std::uint32_t>(timeout_ms, 1U, kWatchdogMostCounts);
    IWDG1->KR = kWatchdogFeed;
    g_watchdog_running = true;
    // Not waited for: the new values reach the watchdog after up to six ticks of its clock as it
    // was divided before (IWDG_SR's PVU and RVU; ST's HAL allows 48 ms). Coming from the chip's
    // loader, which sets the slowest division, that measured 40 ms on the board, with the IMU's
    // interrupt already on: 40 missed steps at every start. Until then the watchdog runs on its
    // old values, a reload of 4095 at /4 or slower: half a second or more, never less.
}

void watchdog_feed() noexcept {
    if (g_watchdog_running) {
        IWDG1->KR = kWatchdogFeed;
    }
}

void system_reset() noexcept {
    NVIC_SystemReset();
}

// RCC's reset status register (RM0433, 8.7.37) keeps a flag for each cause until RMVF clears
// them all, or the power goes. The watchdogs are the independent one, which this firmware
// starts, and the window one, which it doesn't: either means the program stopped being fed.
fw::ResetCause take_reset_cause() noexcept {
    const std::uint32_t flags = RCC->RSR;
    RCC->RSR |= RCC_RSR_RMVF;
    return fw::reset_cause({
        .power_on = (flags & RCC_RSR_PORRSTF) != 0,
        .brown_out = (flags & RCC_RSR_BORRSTF) != 0,
        .pin = (flags & RCC_RSR_PINRSTF) != 0,
        .software = (flags & RCC_RSR_SFTRSTF) != 0,
        .watchdog = (flags & (RCC_RSR_IWDG1RSTF | RCC_RSR_WWDG1RSTF)) != 0,
    });
}

} // namespace hal
