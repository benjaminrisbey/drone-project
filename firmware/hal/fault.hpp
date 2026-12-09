// When the program crashes (docs/firmware/index.md, "When the program crashes").
//
// Each chip family's fault.cpp holds the fault handler, which the CPU runs when it can't go on:
// an instruction it doesn't have, a read of an address with nothing there, a jump through a
// broken function pointer. The handler stops the motors (hal::Motors::stop_now), writes down what
// the chip says went wrong in RAM that the start-up code leaves alone, and restarts the chip. The
// next run finds the record here.
#pragma once

#include <fw/fault_report.hpp>

#include <optional>

namespace hal {

// What the fault handler wrote down before the restart that began this run, if the run before
// ended in a fault. Clears it, so it's found only once: call this once, early in main().
[[nodiscard]] std::optional<fw::FaultReport> take_fault_report() noexcept;

} // namespace hal
