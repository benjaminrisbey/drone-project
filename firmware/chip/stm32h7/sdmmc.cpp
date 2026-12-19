// The microSD card on the H743's SDMMC1 (RM0433, chapter 55), as the SD Physical Layer
// Simplified Specification sets a card up, and as ST's HAL drives this controller
// (stm32h7xx_hal_sd.c, stm32h7xx_ll_sdmmc.c).
//
// Commands go out on the CMD line and the card answers there; data travels on D0 to D3. The
// controller sends a command when CMD is written with CPSMEN, and with CMDTRANS as well it moves
// the data block by block once the card has answered: its own DMA (IDMA) takes it from memory or
// puts it there. Its kernel clock is PLL1's Q output (RCC_D1CCIPR.SDMMCSEL as it is after reset):
// 100 MHz on the Lucid, divided by 2 x CLKDIV for the card: 400 kHz while the card starts, as SD
// requires, then 25 MHz, SD's "default speed".
//
// A write: CMD25 (or CMD24 for one block) with the data; when DATAEND says it has all gone out,
// CMD12 ends a CMD25; then the card goes on storing it, holding D0 low, which this controller
// doesn't flag once the data has gone. So, as ST's FatFs glue does, CMD13 asks the card its state
// until it is back in "transfer", ready for more. Each step is a check of the flags in poll(), so
// nothing waits for the card to take the data or to store it. What poll() and start_write() do
// wait for is the card's answer to a command (CMD24 or 25, CMD12, CMD13): a few microseconds at
// 25 MHz. The controller itself gives a command up after 64 clock periods (CTIMEOUT), 2.6 us;
// kCommandTimeoutUs is only for a controller that has stopped answering.

#include "hal/sd_card.hpp"

#include "chip/stm32h7/clocks.hpp"
#include "hal/system.hpp"
#include "hal/time.hpp"

#include <algorithm>
#include <stm32h7xx.h>

namespace hal {

namespace {

constexpr std::uint32_t kInitHz = 400'000;
constexpr std::uint32_t kTransferHz = 25'000'000;
// How long a command's answer may take: 64 clock periods at most by the specification, which at
// 400 kHz is 160 us. Generous, for a card that is slow to wake.
constexpr std::uint32_t kCommandTimeoutUs = 10'000;
// How long a card may take to leave its start-up after the first ACMD41 (the specification
// allows a second).
constexpr std::uint32_t kStartUpMs = 1000;
// How long a read may take, and a write in all: data, then the card storing it. SD allows 250 ms
// for a block to be stored, 500 for a card over 32 GB.
constexpr std::uint32_t kReadTimeoutMs = 100;
constexpr std::uint32_t kWriteTimeoutMs = 1000;
// A read at its slowest: its command, its data, and the command that stops it after an error,
// each to its timeout, and a few milliseconds for the counts' steps.
static_assert((2U * kCommandTimeoutUs / 1000U) + kReadTimeoutMs + 5U <= hal::SdCard::kMostReadMs,
              "SdCard::kMostReadMs must cover read()'s timeouts");
// How often CMD13 asks whether a write has been stored.
constexpr std::uint32_t kStatusEveryUs = 200;

// R1, the card's status: any of these bits is an error (the specification's table 4-42).
constexpr std::uint32_t kR1Errors = 0xFDFFE008U;
// R1's CURRENT_STATE, bits 12:9, and READY_FOR_DATA, bit 8.
constexpr std::uint32_t kStateTransfer = 4;
constexpr std::uint32_t kReadyForData = 1U << 8U;

constexpr std::uint32_t kAllFlags =
    SDMMC_ICR_CCRCFAILC | SDMMC_ICR_DCRCFAILC | SDMMC_ICR_CTIMEOUTC | SDMMC_ICR_DTIMEOUTC |
    SDMMC_ICR_TXUNDERRC | SDMMC_ICR_RXOVERRC | SDMMC_ICR_CMDRENDC | SDMMC_ICR_CMDSENTC |
    SDMMC_ICR_DATAENDC | SDMMC_ICR_DHOLDC | SDMMC_ICR_DBCKENDC | SDMMC_ICR_DABORTC |
    SDMMC_ICR_BUSYD0ENDC | SDMMC_ICR_SDIOITC | SDMMC_ICR_ACKFAILC | SDMMC_ICR_ACKTIMEOUTC |
    SDMMC_ICR_VSWENDC | SDMMC_ICR_CKSTOPC | SDMMC_ICR_IDMATEC | SDMMC_ICR_IDMABTCC;
constexpr std::uint32_t kDataErrors = SDMMC_STA_DCRCFAIL | SDMMC_STA_DTIMEOUT | SDMMC_STA_TXUNDERR |
                                      SDMMC_STA_RXOVERR | SDMMC_STA_IDMATE;

enum class Response : std::uint8_t {
    None,
    Short,      // 48 bits, CRC checked: R1, R6, R7
    ShortNoCrc, // 48 bits, no CRC to check: R3, ACMD41's answer
    Long,       // 136 bits: R2, the CID and the CSD
};

enum class Step : std::uint8_t { None, Data, Status, Failed };

struct Card {
    bool ready{};
    bool high_capacity{}; // block addressed (SDHC, SDXC); else byte addressed (SDSC)
    std::uint32_t rca{};  // the address the card chose, in bits 31:16 as commands want it
    std::uint32_t blocks{};
    std::array<std::uint32_t, 4> cid{};
    // The write in progress.
    Step step{Step::None};
    bool multiple{};
    std::uint32_t started_ms{};
    std::uint32_t asked_us{};
};

Card g_card;

void clear_flags() noexcept {
    SDMMC1->ICR = kAllFlags;
}

// Sends one command and waits for its answer. `data` marks one that starts a transfer (CMDTRANS),
// `stop` CMD12 ending one (CMDSTOP). False on a timeout or a CRC that doesn't match.
bool command(std::uint32_t index, std::uint32_t argument, Response response, bool data = false,
             bool stop = false) noexcept {
    const std::uint32_t start = micros();
    while ((SDMMC1->STA & SDMMC_STA_CPSMACT) != 0) {
        if (micros() - start > kCommandTimeoutUs) {
            return false;
        }
    }
    SDMMC1->ICR = SDMMC_ICR_CCRCFAILC | SDMMC_ICR_CTIMEOUTC | SDMMC_ICR_CMDRENDC |
                  SDMMC_ICR_CMDSENTC | SDMMC_ICR_BUSYD0ENDC;
    std::uint32_t wait = 0;
    switch (response) {
    case Response::None:
        break;
    case Response::Short:
        wait = SDMMC_CMD_WAITRESP_0;
        break;
    case Response::ShortNoCrc:
        wait = SDMMC_CMD_WAITRESP_1;
        break;
    case Response::Long:
        wait = SDMMC_CMD_WAITRESP_0 | SDMMC_CMD_WAITRESP_1;
        break;
    }
    SDMMC1->ARG = argument;
    SDMMC1->CMD = (index & SDMMC_CMD_CMDINDEX) | wait | (data ? SDMMC_CMD_CMDTRANS : 0U) |
                  (stop ? SDMMC_CMD_CMDSTOP : 0U) | SDMMC_CMD_CPSMEN;

    const std::uint32_t done = response == Response::None ? SDMMC_STA_CMDSENT : SDMMC_STA_CMDREND;
    for (;;) {
        const std::uint32_t sta = SDMMC1->STA;
        if ((sta & SDMMC_STA_CTIMEOUT) != 0) {
            return false;
        }
        if ((sta & SDMMC_STA_CCRCFAIL) != 0) {
            // ACMD41's answer has no CRC to check: the controller flags it, and it is fine.
            return response == Response::ShortNoCrc;
        }
        if ((sta & done) != 0) {
            return true;
        }
        if (micros() - start > kCommandTimeoutUs) {
            return false;
        }
    }
}

// A command answered with R1: also false if the card's status says something went wrong.
bool command_r1(std::uint32_t index, std::uint32_t argument, bool data = false,
                bool stop = false) noexcept {
    return command(index, argument, Response::Short, data, stop) &&
           (SDMMC1->RESP1 & kR1Errors) == 0;
}

// ACMD<index>: CMD55 first, then the command.
bool app_command(std::uint32_t index, std::uint32_t argument, Response response) noexcept {
    return command_r1(55, g_card.rca, false) && command(index, argument, response);
}

void set_clock(std::uint32_t hz, bool four_bits) noexcept {
    const std::uint32_t kernel = chip::pll1_q_hz();
    // The card's clock is kernel / (2 x CLKDIV): the next divider up that doesn't exceed `hz`.
    std::uint32_t div = (kernel + (2U * hz) - 1U) / (2U * hz);
    div = std::min<std::uint32_t>(std::max<std::uint32_t>(div, 1U), SDMMC_CLKCR_CLKDIV);
    SDMMC1->CLKCR = div | (four_bits ? SDMMC_CLKCR_WIDBUS_0 : 0U);
}

// The address a command takes for block `lba`.
std::uint32_t address(std::uint32_t lba) noexcept {
    return g_card.high_capacity ? lba : lba * static_cast<std::uint32_t>(kSdBlock);
}

// Sets the data path up for `bytes` to or from `buffer`, through the controller's DMA.
void start_data(std::uintptr_t buffer, std::size_t bytes, bool to_card) noexcept {
    SDMMC1->DCTRL = 0;
    clear_flags();
    SDMMC1->DTIMER = (kTransferHz / 1000U) * (to_card ? kWriteTimeoutMs : kReadTimeoutMs);
    SDMMC1->DLEN = static_cast<std::uint32_t>(bytes);
    // Blocks of 2^9 bytes; DTDIR for card to controller. The transfer starts with the command.
    SDMMC1->DCTRL = (9U << SDMMC_DCTRL_DBLOCKSIZE_Pos) | (to_card ? 0U : SDMMC_DCTRL_DTDIR);
    SDMMC1->IDMABASE0 = static_cast<std::uint32_t>(buffer);
    SDMMC1->IDMACTRL = SDMMC_IDMA_IDMAEN;
}

void end_data() noexcept {
    SDMMC1->IDMACTRL = 0;
    SDMMC1->DCTRL = 0;
    clear_flags();
}

bool whole_blocks(std::size_t bytes) noexcept {
    return bytes > 0 && bytes % kSdBlock == 0;
}

} // namespace

bool SdCard::init(const SdCardConfig& cfg) noexcept {
    g_card = Card{};
    RCC->AHB3ENR |= RCC_AHB3ENR_SDMMC1EN;
    (void)RCC->AHB3ENR;
    RCC->AHB3RSTR |= RCC_AHB3RSTR_SDMMC1RST;
    RCC->AHB3RSTR &= ~RCC_AHB3RSTR_SDMMC1RST;
    if (chip::pll1_q_hz() == 0) {
        return false;
    }

    // The command and data lines are open drain on the card's side: pulled up, as the
    // specification asks (the board may pull them up too). The clock is driven.
    gpio_alternate(cfg.clock, cfg.af);
    gpio_alternate(cfg.command, cfg.af, Pull::Up);
    for (const Pin& pin : cfg.data) {
        gpio_alternate(pin, cfg.af, Pull::Up);
    }

    set_clock(kInitHz, false);
    SDMMC1->POWER = SDMMC_POWER_PWRCTRL; // 0b11: on
    delay_ms(2); // at least 74 clock periods before the first command: 185 us at 400 kHz

    // CMD0: back to idle. CMD8: the supply's range, 2.7 to 3.6 V (0x1), and a pattern (0xAA) to
    // echo. A card of version 2 or later answers; an older one doesn't, and is started anyway.
    (void)command(0, 0, Response::None);
    const bool version2 = command(8, 0x1AAU, Response::Short);
    if (version2 && (SDMMC1->RESP1 & 0xFFFU) != 0x1AAU) {
        return false;
    }
    if (!version2) {
        (void)command(0, 0, Response::None);
    }

    // ACMD41 until the card says its start-up is over (bit 31), asking for the 3.2 to 3.4 V
    // window and, from a version 2 card, high capacity (HCS, bit 30).
    const std::uint32_t argument = 0x00300000U | (version2 ? 0x40000000U : 0U);
    const std::uint32_t start = millis();
    std::uint32_t ocr = 0;
    for (;;) {
        watchdog_feed();
        if (!app_command(41, argument, Response::ShortNoCrc)) {
            return false;
        }
        ocr = SDMMC1->RESP1;
        if ((ocr & 0x80000000U) != 0) {
            break;
        }
        if (millis() - start > kStartUpMs) {
            return false;
        }
        delay_ms(1);
    }
    g_card.high_capacity = (ocr & 0x40000000U) != 0;

    // CMD2, its identity; CMD3, the address it chooses; CMD9, its CSD, for its size.
    if (!command(2, 0, Response::Long)) {
        return false;
    }
    g_card.cid = {SDMMC1->RESP1, SDMMC1->RESP2, SDMMC1->RESP3, SDMMC1->RESP4};
    if (!command(3, 0, Response::Short)) {
        return false;
    }
    g_card.rca = SDMMC1->RESP1 & 0xFFFF0000U;
    if (!command(9, g_card.rca, Response::Long)) {
        return false;
    }
    const std::uint32_t csd0 = SDMMC1->RESP1; // bits 127:96
    const std::uint32_t csd1 = SDMMC1->RESP2; // 95:64
    const std::uint32_t csd2 = SDMMC1->RESP3; // 63:32
    if ((csd0 >> 30U) == 1U) {
        // CSD version 2 (SDHC, SDXC): C_SIZE, bits 69:48, in units of 512 KiB.
        const std::uint32_t c_size = ((csd1 & 0x3FU) << 16U) | (csd2 >> 16U);
        g_card.blocks = (c_size + 1U) * 1024U;
    } else {
        // CSD version 1: (C_SIZE + 1) x 2^(C_SIZE_MULT + 2) blocks of 2^READ_BL_LEN bytes.
        const std::uint32_t read_bl_len = (csd1 >> 16U) & 0xFU;
        const std::uint32_t c_size = ((csd1 & 0x3FFU) << 2U) | (csd2 >> 30U);
        const std::uint32_t mult = (csd2 >> 15U) & 0x7U;
        g_card.blocks = ((c_size + 1U) << (mult + 2U + read_bl_len)) / kSdBlock;
    }

    // CMD7 selects it; ACMD6 with 2 widens its bus to 4 bits, and the controller's with it;
    // CMD16 sets an SDSC card's block to 512 bytes (the others' always is). Then full speed.
    if (!command_r1(7, g_card.rca) || !app_command(6, 2, Response::Short) ||
        (!g_card.high_capacity && !command_r1(16, kSdBlock))) {
        return false;
    }
    set_clock(kTransferHz, true);
    g_card.ready = true;
    return true;
}

bool SdCard::ready() const noexcept {
    return g_card.ready;
}

std::uint32_t SdCard::blocks() const noexcept {
    return g_card.blocks;
}

std::array<std::uint32_t, 4> SdCard::cid() const noexcept {
    return g_card.cid;
}

bool SdCard::read(std::uint32_t lba, std::span<std::uint8_t> out) noexcept {
    if (!g_card.ready || g_card.step == Step::Data || g_card.step == Step::Status ||
        !whole_blocks(out.size())) {
        return false;
    }
    const bool multiple = out.size() > kSdBlock;
    start_data(reinterpret_cast<std::uintptr_t>(out.data()), out.size(), false);
    if (!command_r1(multiple ? 18 : 17, address(lba), true)) {
        end_data();
        return false;
    }
    const std::uint32_t start = millis();
    bool ok = false;
    for (;;) {
        const std::uint32_t sta = SDMMC1->STA;
        if ((sta & kDataErrors) != 0) {
            break;
        }
        if ((sta & SDMMC_STA_DATAEND) != 0) {
            ok = true;
            break;
        }
        if (millis() - start > kReadTimeoutMs) {
            break;
        }
    }
    if (multiple || !ok) {
        ok = command_r1(12, 0, false, true) && ok;
    }
    end_data();
    return ok;
}

bool SdCard::start_write(std::uint32_t lba, std::span<const std::uint8_t> data) noexcept {
    if (!g_card.ready || g_card.step == Step::Data || g_card.step == Step::Status ||
        g_card.step == Step::Failed || !whole_blocks(data.size())) {
        return false;
    }
    g_card.multiple = data.size() > kSdBlock;
    start_data(reinterpret_cast<std::uintptr_t>(data.data()), data.size(), true);
    if (!command_r1(g_card.multiple ? 25 : 24, address(lba), true)) {
        end_data();
        g_card.step = Step::Failed;
        return false;
    }
    g_card.step = Step::Data;
    g_card.started_ms = millis();
    return true;
}

SdCard::Write SdCard::poll() noexcept {
    switch (g_card.step) {
    case Step::None:
        return Write::Idle;
    case Step::Failed:
        return Write::Failed;
    case Step::Data: {
        const std::uint32_t sta = SDMMC1->STA;
        const bool late = millis() - g_card.started_ms > kWriteTimeoutMs;
        if ((sta & kDataErrors) != 0 || late) {
            (void)command_r1(12, 0, false, true);
            end_data();
            g_card.step = Step::Failed;
            return Write::Failed;
        }
        if ((sta & SDMMC_STA_DATAEND) == 0) {
            return Write::Busy;
        }
        const bool stopped = !g_card.multiple || command_r1(12, 0, false, true);
        end_data();
        if (!stopped) {
            g_card.step = Step::Failed;
            return Write::Failed;
        }
        g_card.step = Step::Status;
        g_card.asked_us = micros();
        return Write::Busy;
    }
    case Step::Status: {
        if (micros() - g_card.asked_us < kStatusEveryUs) {
            return Write::Busy;
        }
        g_card.asked_us = micros();
        // CMD13: the card's status, and in it its state: "transfer", and ready for data, once
        // it has stored what it was sent.
        if (!command_r1(13, g_card.rca)) {
            g_card.step = Step::Failed;
            return Write::Failed;
        }
        const std::uint32_t status = SDMMC1->RESP1;
        if (((status >> 9U) & 0xFU) == kStateTransfer && (status & kReadyForData) != 0) {
            g_card.step = Step::None;
            return Write::Idle;
        }
        if (millis() - g_card.started_ms > kWriteTimeoutMs) {
            g_card.step = Step::Failed;
            return Write::Failed;
        }
        return Write::Busy;
    }
    }
    return Write::Failed;
}

} // namespace hal
