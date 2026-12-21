// The STM32H7's analog-to-digital converter behind hal/adc.hpp (RM0433, chapter 25).
//
// The chip has three converters. This is ADC3: the only one that can read the chip's reference
// voltage and its temperature sensor, and the Lucid's battery pins reach it too.
//
// Its clock is the bus's, divided by 4 (ADC_CCR's CKMODE = 11), which needs no PLL of its own.
// A "revision V" chip halves it once more inside the converter, so with the bus at 200 MHz the
// converter runs at 25 MHz, and BOOST, which tells its analog parts how fast that is, is set to
// match. Revision Y differs in both (no halving, one BOOST bit, a lower limit), and we have none
// to try: init() refuses it.
//
// Readings are 16 bits, the chip's default, one at a time, each started by the program. Each
// samples its input for 810.5 clock periods, the longest the chip offers (32 us at 25 MHz):
// the battery's divider is a weak source, and the two inputs inside the chip need 4.3 and 9 us
// (DS12110, tables 117 and 180).
//
// Things this chip wants that others don't:
//   - Every write of ADC_CR leaves its command bits 0 but the one meant. They read as 1 while
//     what they started is going on, so a plain |= of another bit would ask for it again.
//   - A pin must be named twice: in the sequence to convert, and in ADC_PCSEL, which closes the
//     pin's switch ahead of time.
//   - ADC_CFGR keeps its top bit (JQDIS) set, as a reset leaves it. Cleared, it turns on a queue
//     for a second kind of conversion, which is what this chip's list of faults is about
//     (ES0392, 2.9); nothing here uses that kind.

#include "hal/adc.hpp"

#include "chip/stm32h7/clocks.hpp"
#include "hal/time.hpp"

#include <stm32h7xx.h>

#include <cstdint>
#include <optional>

namespace hal {
namespace {

// ADC3's inputs: 0 .. 16 are pins, and three are inside the chip (RM0433, table 209). The
// first of the three is the coin-cell pin's voltage, which nothing here reads.
constexpr std::uint8_t kFirstInside = 17;
constexpr std::uint8_t kTemperatureChannel = 18;
constexpr std::uint8_t kReferenceChannel = 19;
constexpr std::uint8_t kChannels = 20;

// What the factory measured on this very chip and stored in it (DS12110, tables 118 and 181):
// 16-bit readings taken with the supply at 3.3 V, of the reference at 30 C and of the
// temperature sensor at 30 C and when hot. Hot is 130 C on revision V and 110 C before it.
constexpr std::uintptr_t kReferenceAtFactory = 0x1FF1E860UL;
constexpr std::uintptr_t kTemperatureAtCool = 0x1FF1E820UL;
constexpr std::uintptr_t kTemperatureAtHot = 0x1FF1E840UL;
constexpr float kFactorySupplyVolts = 3.3F;
constexpr float kCoolC = 30.0F;

// Revision Y and the ones before it, which ST's own driver tells from the later ones this way.
bool early_revision() noexcept {
    constexpr std::uint32_t kRevisionY = 0x1003U;
    return (DBGMCU->IDCODE >> DBGMCU_IDCODE_REV_ID_Pos) <= kRevisionY;
}

std::uint16_t factory_reading(std::uintptr_t address) noexcept {
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast,performance-no-int-to-ptr)
    return *reinterpret_cast<const volatile std::uint16_t*>(address);
}

// ADC_CR's command bits: see the top of the file.
constexpr std::uint32_t kCommandBits = ADC_CR_ADCAL | ADC_CR_JADSTP | ADC_CR_ADSTP |
                                       ADC_CR_JADSTART | ADC_CR_ADSTART | ADC_CR_ADDIS |
                                       ADC_CR_ADEN;

// Clears `clear` and sets `set` in ADC_CR, giving no command but one in `set`.
void write_cr(std::uint32_t clear, std::uint32_t set) noexcept {
    ADC3->CR = (ADC3->CR & ~(kCommandBits | clear)) | set;
}

bool wait_until(const volatile std::uint32_t& reg, std::uint32_t mask, std::uint32_t want,
                std::uint32_t timeout_us) noexcept {
    const std::uint32_t start = micros();
    while ((reg & mask) != want) {
        if (micros() - start > timeout_us) {
            return false;
        }
    }
    return true;
}

// How long the converter's regulator takes to settle (DS12110, table 174: 10 us at most), and
// how long the reference and the temperature sensor take to start (5 and 25.2 us at most), each
// with room to spare.
constexpr std::uint32_t kRegulatorUs = 50;
constexpr std::uint32_t kInsidesStartUs = 200;
// Calibration with the linearity part is 165 010 clock periods: 6.6 ms at 25 MHz.
constexpr std::uint32_t kCalibrationUs = 100'000;
constexpr std::uint32_t kEnableUs = 10'000;
// One reading is 819 clock periods, 810.5 to sample and 8.5 to convert: 33 us at 25 MHz.
constexpr std::uint32_t kReadingUs = 1'000;
// The fastest the converter may be clocked (DS12110, table 174).
constexpr std::uint32_t kFastestHz = 50'000'000;

// The longest sampling time, 810.5 clock periods (SMP = 111), for every input.
constexpr std::uint32_t kSampleLongest = 0x7U;

std::uint32_t g_clock_hz = 0;
bool g_running = false;
bool g_converting = false;

} // namespace

AdcInput Adc::reference() noexcept {
    return AdcInput{.channel = kReferenceChannel};
}

AdcInput Adc::temperature() noexcept {
    return AdcInput{.channel = kTemperatureChannel};
}

std::uint32_t Adc::clock_hz() noexcept {
    return g_clock_hz;
}

bool Adc::init() noexcept {
    g_running = false;
    g_converting = false;
    g_clock_hz = 0;

    // Revision Y and earlier: see the top of the file.
    if (early_revision()) {
        return false;
    }

    // The three converters' other clock, the one this doesn't convert with, pointed at a clock
    // that is running: the chip's 64 MHz oscillator, in place of a PLL the board never starts.
    // A precaution borrowed from Betaflight, whose code says, with a question mark, that ADC3
    // sometimes fails to calibrate without it. Ours never failed either way, in 400 starts with
    // this line and 150 without (docs/firmware/5-lucid-h7.md, "Step 7"), so it is kept as
    // cheap, not as proven.
    RCC->D3CCIPR = (RCC->D3CCIPR & ~RCC_D3CCIPR_ADCSEL) | RCC_D3CCIPR_ADCSEL_1;

    // The bus clock for its registers, and the converter put back as a reset leaves it, so this
    // works the same whatever ran before.
    RCC->AHB4ENR |= RCC_AHB4ENR_ADC3EN;
    (void)RCC->AHB4ENR; // the clock takes two cycles to arrive
    RCC->AHB4RSTR |= RCC_AHB4RSTR_ADC3RST;
    RCC->AHB4RSTR &= ~RCC_AHB4RSTR_ADC3RST;
    delay_us(10);

    // Its own clock, the bus's divided by 4, and the two inputs inside the chip switched on.
    // All of ADC_CCR may only change while the converter is disabled, as it is now.
    ADC3_COMMON->CCR = ADC_CCR_CKMODE_1 | ADC_CCR_CKMODE_0 | ADC_CCR_VREFEN | ADC_CCR_TSEN;
    const std::uint32_t clock_hz = chip::hclk_hz() / 4U / 2U;
    if (clock_hz > kFastestHz) {
        return false;
    }

    // BOOST for that speed (RM0433, ADC_CR): 00 up to 6.25 MHz, 01 to 12.5, 10 to 25, 11 to 50.
    std::uint32_t boost = ADC_CR_BOOST_1 | ADC_CR_BOOST_0;
    if (clock_hz <= 6'250'000U) {
        boost = 0;
    } else if (clock_hz <= 12'500'000U) {
        boost = ADC_CR_BOOST_0;
    } else if (clock_hz <= 25'000'000U) {
        boost = ADC_CR_BOOST_1;
    }

    // Out of deep power-down, then its regulator on, then wait for the regulator.
    write_cr(ADC_CR_DEEPPWD, 0);
    write_cr(0, ADC_CR_ADVREGEN);
    delay_us(kRegulatorUs);
    write_cr(ADC_CR_BOOST, boost);

    // Calibration, for inputs measured against ground (ADCALDIF = 0): the offset, and with
    // ADCALLIN the linearity too. ST's note on this converter (AN5354) says it must have
    // linearity values from somewhere before it is used, and would rather they were the
    // factory's, loaded from the chip. The board read the same without any: the wiki's step 7.
    write_cr(ADC_CR_ADCALDIF, ADC_CR_ADCALLIN | ADC_CR_ADCAL);
    if (!wait_until(ADC3->CR, ADC_CR_ADCAL, 0, kCalibrationUs)) {
        return false;
    }

    // Enabled, and ready when it says so. An enable given within four clock periods of the
    // calibration's end is dropped, ST's driver says, and its answer is this one's too: wait a
    // little, then ask again for as long as the converter says it isn't enabled.
    delay_us(10);
    if ((ADC3->CR & kCommandBits) != 0) {
        return false;
    }
    ADC3->ISR = ADC_ISR_ADRDY; // written as 1 to clear
    const std::uint32_t enable_start = micros();
    while ((ADC3->ISR & ADC_ISR_ADRDY) == 0) {
        if ((ADC3->CR & ADC_CR_ADEN) == 0) {
            write_cr(0, ADC_CR_ADEN);
        }
        if (micros() - enable_start > kEnableUs) {
            return false;
        }
    }

    // One reading per start, 16 bits, started by the program, and a new reading replaces an
    // untaken one. JQDIS is the register's reset value, kept.
    ADC3->CFGR = ADC_CFGR_JQDIS | ADC_CFGR_OVRMOD;
    ADC3->CFGR2 = 0;
    // The longest sampling time for every input.
    std::uint32_t sample = 0;
    for (std::uint32_t i = 0; i < 10U; ++i) {
        sample |= kSampleLongest << (i * 3U);
    }
    ADC3->SMPR1 = sample;
    ADC3->SMPR2 = sample;
    ADC3->PCSEL = 0;

    delay_us(kInsidesStartUs);
    g_clock_hz = clock_hz;
    g_running = true;
    return true;
}

bool Adc::start(AdcInput input) noexcept {
    if (!g_running || g_converting || input.channel >= kChannels ||
        (ADC3->CR & ADC_CR_ADSTART) != 0) {
        return false;
    }
    // A pin's switch closed (for the inputs inside the chip the manual asks for nothing, and
    // ST's driver sets nothing), and a sequence of one: this input.
    if (input.channel < kFirstInside) {
        ADC3->PCSEL |= 1UL << input.channel;
    }
    ADC3->SQR1 = static_cast<std::uint32_t>(input.channel) << ADC_SQR1_SQ1_Pos;
    ADC3->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR; // written as 1 to clear
    write_cr(0, ADC_CR_ADSTART);
    g_converting = true;
    return true;
}

std::optional<std::uint16_t> Adc::result() noexcept {
    if (!g_converting || (ADC3->ISR & ADC_ISR_EOC) == 0) {
        return std::nullopt;
    }
    g_converting = false;
    return static_cast<std::uint16_t>(ADC3->DR & 0xFFFFU); // reading it clears EOC
}

void Adc::abandon() noexcept {
    if (!g_converting) {
        return;
    }
    // ADSTP is only taken while a reading is going (ADSTART reads 1), and the converter clears
    // both once it has stopped. start() looks at ADSTART, so it refuses until then.
    if ((ADC3->CR & ADC_CR_ADSTART) != 0) {
        write_cr(0, ADC_CR_ADSTP);
    }
    g_converting = false;
}

std::optional<std::uint16_t> Adc::read(AdcInput input) noexcept {
    if (!start(input)) {
        return std::nullopt;
    }
    if (!wait_until(ADC3->ISR, ADC_ISR_EOC, ADC_ISR_EOC, kReadingUs)) {
        // Stopped, so the next start() isn't refused for this one's sake.
        write_cr(0, ADC_CR_ADSTP);
        (void)wait_until(ADC3->CR, ADC_CR_ADSTP, 0, kReadingUs);
        g_converting = false;
        return std::nullopt;
    }
    return result();
}

float Adc::supply_volts(std::uint16_t reference) noexcept {
    if (reference == 0) {
        return 0.0F;
    }
    // The reference is the same voltage now as at the factory, so its reading goes down as the
    // supply goes up, in proportion.
    return kFactorySupplyVolts * static_cast<float>(factory_reading(kReferenceAtFactory)) /
           static_cast<float>(reference);
}

float Adc::temperature_c(std::uint16_t reading, float supply_volts) noexcept {
    const auto cool = static_cast<float>(factory_reading(kTemperatureAtCool));
    const auto hot = static_cast<float>(factory_reading(kTemperatureAtHot));
    if (hot <= cool) {
        return 0.0F;
    }
    const float hot_c = early_revision() ? 110.0F : 130.0F;
    // The reading as it would have been with the factory's supply, then a straight line through
    // the factory's two points.
    const float as_at_factory = static_cast<float>(reading) * supply_volts / kFactorySupplyVolts;
    return kCoolC + ((as_at_factory - cool) * (hot_c - kCoolC) / (hot - cool));
}

} // namespace hal
