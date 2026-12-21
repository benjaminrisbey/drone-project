// The Lucid H7's four motor outputs, on two timers with two motors each: motors 1 and 2 are TIM3's
// channels 3 and 4 (PB0, PB1), motors 3 and 4 are TIM5's channels 1 and 2 (PA0, PA1), all
// alternate function 2. Each channel is in PWM mode: its pin is high from the start of the
// timer's period until the count reaches the channel's compare register (CCR), so the CCR is the
// pulse's width.
//
// PWM: both timers count at 1 MHz with a 2500 us period (400 Hz), and each CCR is the pulse width
// in microseconds, 1000 to 2000.
//
// DShot: both timers count at 200 MHz and one period is one bit's slot, so a frame needs a new
// CCR value every 1.7 us: too fast for code, so DMA does it. A timer's "DMA burst" (TIMx_DCR and
// TIMx_DMAR) rewrites several registers at every update event (the end of a period). Here each
// timer rewrites its two CCRs from a buffer of its own: slot k of its motor m (0 or 1) is
// buffer[k * 2 + m]. After the 16 bit slots come two slots of 0, which leave the lines low until
// the next frame.
//
// That takes a DMA stream for each timer: DMA1's streams 0 and 1. On the H7 any stream can serve
// any request: the request multiplexer in front of it, DMAMUX1, is told which.
//
// The two timers are started one after the other, so motors 3 and 4's frame begins some tens of
// nanoseconds after motors 1 and 2's.
//
// A frame is over in 30 us at DShot600 and 60 at DShot300, and the DMA streams switch
// themselves off as it ends. One asked for while they are still on is skipped, and counted. But
// if they are still on long after (kFrameMostUs), the frame isn't going out any more: the DMA or
// its timer has stopped. Then the timers and the streams are all set up again, as init() set
// them up, and the new frame is sent: otherwise every frame from then on would be skipped.
//
// The buffers are in AXI SRAM, because DMA can't reach DTCM, where the rest of our variables are
// (stm32h743.ld). The data cache is off (board.cpp). Should it be turned on, each frame's buffers
// are cleaned before the DMA reads them (send_frames()): written out of the cache to the RAM the
// DMA reads, or the DMA would send what was in the buffers before write() filled them.

#include "hal/motors.hpp"

#include "board.hpp"
#include "chip/stm32h7/clocks.hpp"
#include "hal/gpio.hpp"
#include "hal/time.hpp"

#include <proto/dshot.hpp>

#include <array>
#include <cstddef>
#include <span>
#include <stm32h7xx.h>

namespace hal {

namespace {

constexpr std::size_t kMotors = 4;
constexpr std::size_t kPerTimer = 2;
constexpr std::size_t kSlots = proto::kDshotBits + 2;

// The longest a frame can still be going out, with room to spare: the slowest, DShot300, takes
// kSlots bit slots of 3.3 us each.
constexpr std::uint32_t kFrameMostUs = 500;
static_assert(kSlots * 1'000'000U / 300'000U * 4U <= kFrameMostUs);
// How long a DMA stream may take to switch off once told to: it finishes the word it is moving,
// a few bus cycles.
constexpr std::uint32_t kStreamStopUs = 100;

constexpr std::uint32_t kPwmPeriodUs = 2500;
constexpr float kPwmMinUs = 1000.0F;
constexpr float kPwmMaxUs = 2000.0F;

// The DMA reads these while a frame goes out, so write() only fills them between frames. The
// two slots after each motor's 16 bits are never written: they stay 0. The section isn't zeroed
// when the program starts, so init() does that.
using Buffer = std::array<std::uint32_t, kSlots * kPerTimer>;
alignas(32) [[gnu::section(".dma_buffers")]] Buffer g_tim3_buffer;
alignas(32) [[gnu::section(".dma_buffers")]] Buffer g_tim5_buffer;
proto::DshotTiming g_timing{};

// DMAMUX1's numbers for the two timers' update events: DMA_REQUEST_TIM3_UP and
// DMA_REQUEST_TIM5_UP in ST's stm32h7xx_hal_dma.h.
constexpr std::uint32_t kTim3UpdateRequest = 27;
constexpr std::uint32_t kTim5UpdateRequest = 59;

// Stream 0's and stream 1's flags in DMA1's low status register.
constexpr std::uint32_t kStreamFlags =
    DMA_LIFCR_CFEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTCIF0 |
    DMA_LIFCR_CFEIF1 | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTCIF1;

void set_compares(std::uint32_t value) noexcept {
    TIM3->CCR3 = value;
    TIM3->CCR4 = value;
    TIM5->CCR1 = value;
    TIM5->CCR2 = value;
}

// All four channels: PWM mode 1 (high while the count is below the CCR), with "preload": a value
// written to a CCR waits in a holding register and only takes effect at the next update event, so
// a pulse is never cut short or stretched by a write that lands in the middle of it.
void set_up_channels() noexcept {
    constexpr std::uint32_t kPwm1Preload = (0b110U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM3->CCMR2 = kPwm1Preload | (kPwm1Preload << 8U); // channels 3 and 4
    TIM3->CCER = TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM5->CCMR1 = kPwm1Preload | (kPwm1Preload << 8U); // channels 1 and 2
    TIM5->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    for (TIM_TypeDef* timer : {TIM3, TIM5}) {
        timer->CR1 = TIM_CR1_ARPE; // the period is preloaded too
        timer->EGR = TIM_EGR_UG;   // an update event now: everything written above takes effect
    }
}

// Switches a stream off, and waits until it says it is. False if it never does.
bool stop_stream(DMA_Stream_TypeDef* stream) noexcept {
    stream->CR = 0;
    const std::uint32_t start = micros();
    while ((stream->CR & DMA_SxCR_EN) != 0) {
        if (micros() - start > kStreamStopUs) {
            return false;
        }
    }
    return true;
}

// One stream, set to carry `timer`'s burst: from memory to the timer, 32 bits each side, stepping
// through memory, high priority.
void set_up_stream(DMA_Stream_TypeDef* stream, DMAMUX_Channel_TypeDef* mux, std::uint32_t request,
                   TIM_TypeDef* timer) noexcept {
    mux->CCR = request;
    stream->PAR = reinterpret_cast<std::uint32_t>(&timer->DMAR);
    stream->CR =
        DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_PSIZE_1 | DMA_SxCR_MSIZE_1 | DMA_SxCR_PL_1;
    stream->FCR = 0; // "direct mode": each word goes straight through, no FIFO
}

// If the data cache is on, the CPU's writes to `buffer` may still be in it, and the DMA reads
// RAM: so the cache lines that hold it are written out first. The buffers are 32-byte aligned, a
// cache line, so cleaning theirs touches no other variable's. With the cache off there is
// nothing to clean.
void clean_from_cache(Buffer& buffer) noexcept {
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0) {
        SCB_CleanDCache_by_Addr(buffer.data(), static_cast<std::int32_t>(sizeof(buffer)));
    }
}

// Both timers and both streams stopped, whatever they were doing. False if a stream wouldn't.
bool stop_all() noexcept {
    const bool stopped0 = stop_stream(DMA1_Stream0);
    const bool stopped1 = stop_stream(DMA1_Stream1);
    for (TIM_TypeDef* timer : {TIM3, TIM5}) {
        timer->CR1 = 0;
        timer->DIER = 0;
    }
    return stopped0 && stopped1;
}

// The timers and the streams set up for DShot frames, from stopped (stop_all), with every line
// low. `timing` is the bit slot's.
void set_up_dshot(const proto::DshotTiming& timing) noexcept {
    for (TIM_TypeDef* timer : {TIM3, TIM5}) {
        timer->PSC = 0;
        timer->ARR = timing.period - 1U;
    }
    set_compares(0);
    // The bursts: 2 transfers (DBL = 1) into the registers from the timer's first motor
    // channel on (DBA = that CCR's place in the timer's register list). Every update event
    // then asks the DMA for the next two.
    TIM3->DCR = (1U << TIM_DCR_DBL_Pos) | (offsetof(TIM_TypeDef, CCR3) / 4U);
    TIM5->DCR = (1U << TIM_DCR_DBL_Pos) | (offsetof(TIM_TypeDef, CCR1) / 4U);
    TIM3->DIER = TIM_DIER_UDE;
    TIM5->DIER = TIM_DIER_UDE;
    set_up_channels(); // the counters stay stopped: send_frames() starts them for each frame

    set_up_stream(DMA1_Stream0, DMAMUX1_Channel0, kTim3UpdateRequest, TIM3);
    set_up_stream(DMA1_Stream1, DMAMUX1_Channel1, kTim5UpdateRequest, TIM5);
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
    started_ = false;
    RCC->APB1LENR |= RCC_APB1LENR_TIM3EN | RCC_APB1LENR_TIM5EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->AHB1ENR;

    // Whatever an init() before this one left going. A stream that won't stop can't be set up:
    // the pins stay as they are, held low (board::init()), and nothing is sent.
    if (!stop_all()) {
        return false;
    }
    const std::uint32_t timer_hz = chip::timer_hz(false);

    if (protocol == MotorProtocol::Pwm) {
        for (TIM_TypeDef* timer : {TIM3, TIM5}) {
            timer->PSC = (timer_hz / 1'000'000U) - 1U;
            timer->ARR = kPwmPeriodUs - 1U;
        }
        set_compares(static_cast<std::uint32_t>(kPwmMinUs));
        set_up_channels();
        TIM3->CR1 |= TIM_CR1_CEN;
        TIM5->CR1 |= TIM_CR1_CEN;
    } else {
        g_timing = proto::dshot_timing(timer_hz, protocol == MotorProtocol::Dshot300 ? 300U : 600U);
        g_tim3_buffer.fill(0);
        g_tim5_buffer.fill(0);
        set_up_dshot(g_timing);
    }

    // The pins last, once the timers are sending stop: 1000 us pulses on PWM, a low line on DShot.
    // (Until then they are held low, by board::init(). They float only while the chip is in reset
    // or in its USB loader: an ESC's signal input has its own pull-down for that.)
    for (const Pin& pin : board::kMotorPins) {
        gpio_alternate(pin, board::kMotorPinsAf);
    }
    started_ = true;
    write({0.0F, 0.0F, 0.0F, 0.0F});
    return true;
}

void Motors::write(const std::array<float, 4>& commands) noexcept {
    if (!started_) {
        return;
    }
    if (protocol_ == MotorProtocol::Pwm) {
        std::array<std::uint32_t, kMotors> us{};
        for (std::size_t i = 0; i < kMotors; ++i) {
            us[i] = static_cast<std::uint32_t>(kPwmMinUs +
                                               (clamp_unit(commands[i]) * (kPwmMaxUs - kPwmMinUs)));
        }
        TIM3->CCR3 = us[0];
        TIM3->CCR4 = us[1];
        TIM5->CCR1 = us[2];
        TIM5->CCR2 = us[3];
        return;
    }

    std::array<std::uint16_t, 4> frames{};
    for (std::size_t m = 0; m < kMotors; ++m) {
        frames[m] = proto::dshot_frame(proto::dshot_throttle(commands[m]));
    }
    send_frames(frames);
}

bool Motors::write_command(std::size_t motor, std::uint16_t command) noexcept {
    if (!started_ || protocol_ == MotorProtocol::Pwm || motor >= kMotors || command == 0 ||
        command > proto::kDshotCommandMax) {
        return false;
    }
    std::array<std::uint16_t, 4> frames{}; // a frame of 0 is "stop"
    frames[motor] = proto::dshot_frame(command, true);
    send_frames(frames);
    return true;
}

bool Motors::write_command_to_all(std::uint16_t command) noexcept {
    if (!started_ || protocol_ == MotorProtocol::Pwm || command == 0 ||
        command > proto::kDshotCommandMax) {
        return false;
    }
    std::array<std::uint16_t, 4> frames{};
    frames.fill(proto::dshot_frame(command, true));
    send_frames(frames);
    return true;
}

void Motors::send_frames(const std::array<std::uint16_t, 4>& frames) noexcept {
    const std::uint32_t now_us = micros();
    if (((DMA1_Stream0->CR | DMA1_Stream1->CR) & DMA_SxCR_EN) != 0) {
        if (now_us - frame_started_us_ < kFrameMostUs) {
            skipped_ = skipped_ + 1; // the last frame is still going out
            return;
        }
        // It isn't going out any more (see the top of the file): all of it set up again, and
        // this frame sent. If a stream won't even stop, there is nothing to send with: the
        // next frame tries again.
        restarts_ = restarts_ + 1;
        if (!stop_all()) {
            return;
        }
        set_up_dshot(g_timing);
    }
    frame_started_us_ = now_us;
    for (std::size_t m = 0; m < kMotors; ++m) {
        Buffer& buffer = m < kPerTimer ? g_tim3_buffer : g_tim5_buffer;
        (void)proto::dshot_pulses<std::uint32_t>(
            frames[m], g_timing, std::span{buffer}.subspan(m % kPerTimer), kPerTimer);
    }

    // One frame. The counters are stopped while the frame is set up, so that no update event can
    // fall in the middle of a burst and split one slot's values across two periods. (With the
    // counter left running, an earlier self-test found about one frame in fifteen wrong.)
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM5->CR1 &= ~TIM_CR1_CEN;
    // An update event by hand: each count goes back to 0, and each timer asks the DMA for a
    // burst. (It may have been asking since the last frame ended; either way it now asks exactly
    // once.)
    TIM3->EGR = TIM_EGR_UG;
    TIM5->EGR = TIM_EGR_UG;
    clean_from_cache(g_tim3_buffer);
    clean_from_cache(g_tim5_buffer);
    DMA1->LIFCR = kStreamFlags; // clear the last frame's "finished" flags, or a stream won't start
    DMA1_Stream0->M0AR = reinterpret_cast<std::uint32_t>(g_tim3_buffer.data());
    DMA1_Stream0->NDTR = g_tim3_buffer.size();
    DMA1_Stream1->M0AR = reinterpret_cast<std::uint32_t>(g_tim5_buffer.data());
    DMA1_Stream1->NDTR = g_tim5_buffer.size();
    // The buffers are written before the streams start: the CPU's writes to memory and to the DMA's
    // registers go by different paths, which the architecture doesn't keep in order without this.
    __DSB();
    // The DMA answers the waiting requests at once: slot 0's widths go into the CCRs' holding
    // registers.
    DMA1_Stream0->CR |= DMA_SxCR_EN;
    DMA1_Stream1->CR |= DMA_SxCR_EN;
    // Go. The first period is silent; at its end slot 0 takes effect and the DMA fetches slot 1,
    // and so on. After the last slots of 0 the lines stay low and the streams switch themselves
    // off.
    TIM3->CR1 |= TIM_CR1_CEN;
    TIM5->CR1 |= TIM_CR1_CEN;
}

void Motors::stop_now() noexcept {
    // The pins first: plain outputs held low, which nothing a timer or the DMA does can reach.
    // Stopping the timers alone isn't enough: stopped in the middle of a pulse, one holds its
    // line high.
    for (const Pin& pin : board::kMotorPins) {
        gpio_output(pin, false);
    }
    // Then the rest of a DShot frame, and both timers. Before init() has run their clocks are
    // off, and the chip ignores a write to a peripheral whose clock is off.
    DMA1_Stream0->CR &= ~DMA_SxCR_EN;
    DMA1_Stream1->CR &= ~DMA_SxCR_EN;
    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM5->CR1 &= ~TIM_CR1_CEN;
}

} // namespace hal
