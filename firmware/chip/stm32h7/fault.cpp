// The fault handler, on the STM32H743 (docs/firmware/index.md, "When the program crashes").
//
// A fault is the CPU refusing to go on: an instruction it doesn't have, a read or write of an
// address with nothing there, a jump through a broken function pointer. It saves eight registers
// on the stack (the "exception frame") and runs the hard fault handler. A Cortex-M7 also has
// handlers for each kind of fault (memory protection, bus, usage), but until they are switched on
// in SCB->SHCSR every fault comes to the hard fault handler, and CFSR still says which kind it
// was.
//
// ST's start-up file points every handler at one endless loop. That loop is the danger: the CPU
// stops, but the timers don't, and with PWM they go on sending the last pulse by themselves, so
// the motors go on at their last speed. HardFault_Handler below replaces it, and so do the NMI
// handler and the three per-kind fault handlers, which all run the same code. (Those three only
// run if SHCSR switches them on, and the NMI only comes from the crystal's clock-security check,
// which is off: nothing reaches them today. They are here so that nothing that does later can
// leave the motors running.) It
//   1. stops the motors, before anything else can go wrong;
//   2. writes down what the chip says went wrong, in RAM that the start-up code leaves alone
//      (.noinit in the linker script), for the next run to report (FAULT on the settings link);
//   3. restarts the chip, which comes back disarmed with the motors stopped.
// In the air a crash is a fall either way. What this buys is on the bench: the motors stop, and
// the settings page says where the program crashed.
//
// The record is in DTCM, the RAM the data cache never holds, so no cache stands between it and
// the RAM. The RAM's error correction does: the H743 keeps a code for every 32-bit word, and a
// write of less than a word waits inside the chip until later ones push it through. A restart
// loses any still waiting (ST's application note AN5342, and its FAQ "STM32 SRAM / Backup SRAM
// content is not preserved after reset"). So the handler writes the record as whole words, which
// go in at once: reading a word and writing it back whole is one of the two cures the FAQ gives.
//
// To stop at a fault in the debugger instead: `break HardFault_Handler`, then `continue`.

#include "hal/fault.hpp"
#include "hal/motors.hpp"

#include <cstddef>
#include <cstdint>
#include <stm32h7xx.h>

// Outside any namespace, so the debugger finds it by name (`print/x g_fault_record`). In .noinit,
// which the start-up code neither copies nor clears, so it outlives the restart.
[[gnu::section(".noinit")]] fw::FaultRecord g_fault_record;

namespace {

// The registers in the exception frame, in the order the CPU saves them.
enum Stacked : std::size_t { kR0, kR1, kR2, kR3, kR12, kLr, kPc, kXpsr };

} // namespace

// Called by HardFault_Handler below with the address of the exception frame, or nullptr if the
// stack had run out and there is no frame to read. extern "C" so that its assembly can name it,
// and [[gnu::used]] because nothing else calls it.
extern "C" [[gnu::used, noreturn]] void fault_handler(const std::uint32_t* frame) {
    hal::Motors::stop_now();

    // With no frame, the PC, LR and xPSR are 0; CFSR then says the stack ran out (STKERR).
    const fw::FaultReport report{.pc = frame != nullptr ? frame[kPc] : 0U,
                                 .lr = frame != nullptr ? frame[kLr] : 0U,
                                 .xpsr = frame != nullptr ? frame[kXpsr] : 0U,
                                 .cfsr = SCB->CFSR,
                                 .hfsr = SCB->HFSR,
                                 .mmfar = SCB->MMFAR,
                                 .bfar = SCB->BFAR};
    fw::seal_fault(report, g_fault_record);
    // Each word again, as one whole word, however seal_fault() wrote it: see the top of the file.
    for (std::uint32_t& word : g_fault_record) {
        auto* whole = static_cast<volatile std::uint32_t*>(&word);
        *whole = *whole;
    }

    NVIC_SystemReset();
}

// The handler itself is a few instructions of assembly, because it must read the stack pointer
// before any C++ code moves it. Bit 2 of LR says which stack the frame went on: the main stack
// (the only one this firmware uses) or the process stack (an RTOS's tasks would use that). That
// stack's address goes to fault_handler as `frame`.
//
// Unless it is below the stack's lowest address, _sstack (the linker script): then the stack has
// run out, into the unmapped addresses below RAM, and fault_handler couldn't run on it. So the
// main stack starts again from the top, _estack, and fault_handler gets no frame. (The CPU may
// not even get this far, if saving the frame faults in turn: then it stops, and the watchdog
// restarts it.) The addresses are built with movw and movt rather than loaded, so that the
// handler needs nothing but itself.
extern "C" [[gnu::naked]] void HardFault_Handler() {
    asm volatile("tst lr, #4\n"
                 "ite eq\n"
                 "mrseq r0, msp\n"
                 "mrsne r0, psp\n"
                 "movw r1, #:lower16:_sstack\n"
                 "movt r1, #:upper16:_sstack\n"
                 "cmp r0, r1\n"
                 "bhs 1f\n"
                 "movw r1, #:lower16:_estack\n"
                 "movt r1, #:upper16:_estack\n"
                 "msr msp, r1\n"
                 "movs r0, #0\n"
                 "1:\n"
                 "b fault_handler\n");
}

// The other handlers that would otherwise be ST's endless loop, as other names for the one above.
// An NMI leaves CFSR and HFSR as they were, usually 0, so a record with both 0 was most likely one.
// An interrupt with no handler of its own still goes to ST's loop: that is ST's Default_Handler,
// which isn't weak, so it can't be replaced from here.
extern "C" [[gnu::alias("HardFault_Handler")]] void NMI_Handler();
extern "C" [[gnu::alias("HardFault_Handler")]] void MemManage_Handler();
extern "C" [[gnu::alias("HardFault_Handler")]] void BusFault_Handler();
extern "C" [[gnu::alias("HardFault_Handler")]] void UsageFault_Handler();

namespace hal {

std::optional<fw::FaultReport> take_fault_report() noexcept {
    const std::optional<fw::FaultReport> report = fw::unseal_fault(g_fault_record);
    fw::clear_fault(g_fault_record);
    return report;
}

} // namespace hal
