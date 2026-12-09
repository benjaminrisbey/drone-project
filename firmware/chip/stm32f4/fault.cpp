// The fault handler, on the STM32F411 (docs/firmware/index.md, "When the program crashes").
//
// A fault is the CPU refusing to go on: an instruction it doesn't have, a read or write of an
// address with nothing there, a jump through a broken function pointer. It saves eight registers
// on the stack (the "exception frame") and runs the hard fault handler. A Cortex-M4 also has
// handlers for each kind of fault (memory protection, bus, usage), but until they are switched on
// in SCB->SHCSR every fault comes to the hard fault handler, and CFSR still says which kind it
// was.
//
// ST's start-up file points every handler at one endless loop. That loop is the danger: the CPU
// stops, but the timer doesn't, and with PWM it goes on sending the last pulse by itself, so the
// motors go on at their last speed. HardFault_Handler below replaces it. It
//   1. stops the motors, before anything else can go wrong;
//   2. writes down what the chip says went wrong, in RAM that the start-up code leaves alone
//      (.noinit in the linker script), for the next run to report (FAULT on the settings link);
//   3. restarts the chip, which comes back disarmed with the motors stopped.
// In the air a crash is a fall either way. What this buys is on the bench: the motors stop, and
// the settings page says where the program crashed.
//
// To stop at a fault in the debugger instead: `break HardFault_Handler`, then `continue`.

#include "hal/fault.hpp"
#include "hal/motors.hpp"

#include <cstddef>
#include <cstdint>
#include <stm32f4xx.h>

// Outside any namespace, so the debugger finds it by name (`print/x g_fault_record`). In .noinit,
// which the start-up code neither copies nor clears, so it outlives the restart.
[[gnu::section(".noinit")]] fw::FaultRecord g_fault_record;

namespace {

// The registers in the exception frame, in the order the CPU saves them.
enum Stacked : std::size_t { kR0, kR1, kR2, kR3, kR12, kLr, kPc, kXpsr };

} // namespace

// Called by HardFault_Handler below with the address of the exception frame. extern "C" so that
// its assembly can name it, and [[gnu::used]] because nothing else calls it.
extern "C" [[gnu::used, noreturn]] void fault_handler(const std::uint32_t* frame) {
    hal::Motors::stop_now();

    const fw::FaultReport report{.pc = frame[kPc],
                                 .lr = frame[kLr],
                                 .xpsr = frame[kXpsr],
                                 .cfsr = SCB->CFSR,
                                 .hfsr = SCB->HFSR,
                                 .mmfar = SCB->MMFAR,
                                 .bfar = SCB->BFAR};
    fw::seal_fault(report, g_fault_record);

    NVIC_SystemReset();
}

// The handler itself is a few instructions of assembly, because it must read the stack pointer
// before any C++ code moves it. Bit 2 of LR says which stack the frame went on: the main stack
// (the only one this firmware uses) or the process stack (an RTOS's tasks would use that). That
// stack's address goes to fault_handler as `frame`.
extern "C" [[gnu::naked]] void HardFault_Handler() {
    asm volatile("tst lr, #4\n"
                 "ite eq\n"
                 "mrseq r0, msp\n"
                 "mrsne r0, psp\n"
                 "b fault_handler\n");
}

namespace hal {

std::optional<fw::FaultReport> take_fault_report() noexcept {
    const std::optional<fw::FaultReport> report = fw::unseal_fault(g_fault_record);
    fw::clear_fault(g_fault_record);
    return report;
}

} // namespace hal
