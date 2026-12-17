// The Nucleo's four motor outputs on TIM3, channels 1-4 (PA6, PA7, PB0, PB1; alternate function 2).
// Each channel is in PWM mode: its pin is high from the start of the timer's period until the
// count reaches the channel's compare register (CCR), so the CCR is the pulse's width.
//
// PWM: the timer counts at 1 MHz with a 2500 us period (400 Hz), and each CCR is the pulse width
// in microseconds, 1000 to 2000.
//
// DShot: the timer counts at 100 MHz and one period is one bit's slot, so a frame
// needs a new CCR value every 1.7 us: too fast for code, so DMA does it. A timer's "DMA burst"
// (RM0383 13.4.17 and 13.4.18, TIMx_DCR and TIMx_DMAR) rewrites several registers at every
// update event (the end of a period). Here it rewrites all four CCRs from one buffer: slot k of
// motor m is buffer[k * 4 + m]. After the 16 bit slots come two slots of 0, which leave the
// lines low until the next frame. One DMA stream (DMA1 stream 2, channel 5: "TIM3_UP") serves
// all four motors.

#include "hal/motors.hpp"

#include "board.hpp"
#include "chip/stm32f4/clocks.hpp"

#include <proto/dshot.hpp>

#include <array>
#include <cstddef>
#include <stm32f4xx.h>

namespace hal {

namespace {

constexpr std::size_t kMotors = 4;
constexpr std::size_t kSlots = proto::kDshotBits + 2;

constexpr std::uint32_t kPwmPeriodUs = 2500;
constexpr float kPwmMinUs = 1000.0F;
constexpr float kPwmMaxUs = 2000.0F;

// The DMA reads this while a frame goes out, so write() only fills it between frames. The two
// slots after each motor's 16 bits are never written: they stay 0.
std::array<std::uint32_t, kSlots * kMotors> g_dshot_buffer{};
proto::DshotTiming g_timing{};

DMA_Stream_TypeDef* const kStream = DMA1_Stream2;
constexpr std::uint32_t kChannel = 5;
// Stream 2's flags in DMA1's low status register.
constexpr std::uint32_t kStreamFlags =
    DMA_LIFCR_CFEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTCIF2;

void set_compares(std::uint32_t value) noexcept {
    TIM3->CCR1 = value;
    TIM3->CCR2 = value;
    TIM3->CCR3 = value;
    TIM3->CCR4 = value;
}

// All four channels: PWM mode 1 (high while the count is below the CCR), with "preload": a value
// written to a CCR waits in a holding register and only takes effect at the next update event, so
// a pulse is never cut short or stretched by a write that lands in the middle of it.
void set_up_channels() noexcept {
    constexpr std::uint32_t kPwm1Preload = (0b110U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM3->CCMR1 = kPwm1Preload | (kPwm1Preload << 8U); // channels 1 and 2
    TIM3->CCMR2 = kPwm1Preload | (kPwm1Preload << 8U); // channels 3 and 4
    TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM3->CR1 = TIM_CR1_ARPE; // the period is preloaded too
    TIM3->EGR = TIM_EGR_UG;   // an update event now: everything written above takes effect
}

float clamp_unit(float value) noexcept {
    if (!(value > 0.0F)) { // also true for NaN
        return 0.0F;
    }
    return value < 1.0F ? value : 1.0F;
}

} // namespace

bool Motors::init(MotorProtocol protocol) noexcept {
    protocol_ = protocol;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->AHB1ENR;

    TIM3->CR1 = 0;
    TIM3->DIER = 0;
    const std::uint32_t timer_hz = chip::timer_hz(false);

    if (protocol == MotorProtocol::Pwm) {
        TIM3->PSC = (timer_hz / 1'000'000U) - 1U;
        TIM3->ARR = kPwmPeriodUs - 1U;
        set_compares(static_cast<std::uint32_t>(kPwmMinUs));
        set_up_channels();
        TIM3->CR1 |= TIM_CR1_CEN;
    } else {
        g_timing = proto::dshot_timing(timer_hz, protocol == MotorProtocol::Dshot300 ? 300U : 600U);
        TIM3->PSC = 0;
        TIM3->ARR = g_timing.period - 1U;
        set_compares(0);
        // The burst: 4 transfers (DBL = 3) into the registers from CCR1 on (DBA = CCR1's place in
        // the timer's register list). Every update event then asks the DMA for the next four.
        TIM3->DCR = (3U << TIM_DCR_DBL_Pos) | (offsetof(TIM_TypeDef, CCR1) / 4U);
        TIM3->DIER = TIM_DIER_UDE;
        set_up_channels(); // the counter stays stopped: write() starts it for each frame

        kStream->CR = 0;
        while ((kStream->CR & DMA_SxCR_EN) != 0) {
        }
        kStream->PAR = reinterpret_cast<std::uint32_t>(&TIM3->DMAR);
        // From memory to the timer, 32 bits each side, stepping through memory, high priority.
        kStream->CR = (kChannel << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_DIR_0 | DMA_SxCR_MINC |
                      DMA_SxCR_PSIZE_1 | DMA_SxCR_MSIZE_1 | DMA_SxCR_PL_1;
        kStream->FCR = 0; // "direct mode": each word goes straight through, no FIFO
    }

    // The pins last, once the timer is sending stop: 1000 us pulses on PWM, a low line on DShot.
    // (Until then they float, as they do whenever the chip is in reset: an ESC's signal input has
    // its own pull-down for that.)
    for (const Pin& pin : board::kMotorPins) {
        gpio_alternate(pin, board::kMotorPinsAf);
    }
    write({0.0F, 0.0F, 0.0F, 0.0F});
    return true;
}

void Motors::write(const std::array<float, 4>& commands) noexcept {
    if (protocol_ == MotorProtocol::Pwm) {
        std::array<std::uint32_t, kMotors> us{};
        for (std::size_t i = 0; i < kMotors; ++i) {
            us[i] = static_cast<std::uint32_t>(kPwmMinUs +
                                               (clamp_unit(commands[i]) * (kPwmMaxUs - kPwmMinUs)));
        }
        TIM3->CCR1 = us[0];
        TIM3->CCR2 = us[1];
        TIM3->CCR3 = us[2];
        TIM3->CCR4 = us[3];
        return;
    }

    std::array<std::uint16_t, 4> frames{};
    for (std::size_t m = 0; m < kMotors; ++m) {
        frames[m] = proto::dshot_frame(proto::dshot_throttle(commands[m]));
    }
    send_frames(frames);
}

bool Motors::write_command(std::size_t motor, std::uint16_t command) noexcept {
    if (protocol_ == MotorProtocol::Pwm || motor >= kMotors || command == 0 ||
        command > proto::kDshotCommandMax) {
        return false;
    }
    std::array<std::uint16_t, 4> frames{}; // a frame of 0 is "stop"
    frames[motor] = proto::dshot_frame(command, true);
    send_frames(frames);
    return true;
}

void Motors::send_frames(const std::array<std::uint16_t, 4>& frames) noexcept {
    if ((kStream->CR & DMA_SxCR_EN) != 0) {
        skipped_ = skipped_ + 1; // the last frame is still going out
        return;
    }
    for (std::size_t m = 0; m < kMotors; ++m) {
        (void)proto::dshot_pulses<std::uint32_t>(frames[m], g_timing,
                                                 std::span{g_dshot_buffer}.subspan(m), kMotors);
    }

    // One frame. The counter is stopped while the frame is set up, so that no update event can
    // fall in the middle of a burst and split one slot's four values across two periods. (With
    // the counter left running, the self-test found about one frame in fifteen wrong.)
    TIM3->CR1 &= ~TIM_CR1_CEN;
    // An update event by hand: the count goes back to 0, and the timer asks the DMA for a burst.
    // (It may have been asking since the last frame ended; either way it now asks exactly once.)
    TIM3->EGR = TIM_EGR_UG;
    DMA1->LIFCR =
        kStreamFlags; // clear the last frame's "finished" flags, or the stream won't start
    kStream->M0AR = reinterpret_cast<std::uint32_t>(g_dshot_buffer.data());
    kStream->NDTR = g_dshot_buffer.size();
    // The DMA answers the waiting request at once: slot 0's widths go into the CCRs' holding
    // registers.
    kStream->CR |= DMA_SxCR_EN;
    // Go. The first period is silent; at its end slot 0 takes effect and the DMA fetches slot 1,
    // and so on. After the last slots of 0 the lines stay low and the DMA stream switches itself
    // off.
    TIM3->CR1 |= TIM_CR1_CEN;
}

void Motors::stop_now() noexcept {
    // The pins first: plain outputs held low, which nothing the timer or the DMA does can reach.
    // Stopping the timer alone isn't enough: stopped in the middle of a pulse, it holds the line
    // high.
    for (const Pin& pin : board::kMotorPins) {
        gpio_output(pin, false);
    }
    kStream->CR &= ~DMA_SxCR_EN; // the rest of a DShot frame
    TIM3->CR1 &= ~TIM_CR1_CEN;
}

} // namespace hal
