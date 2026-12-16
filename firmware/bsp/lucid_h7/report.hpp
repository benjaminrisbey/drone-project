// A page of text that outlives a restart, for the computer to read back through the chip's USB
// loader: how the Lucid reports while it has no serial link to the computer.
//
// A program writes its report here, then calls board::restart_into_loader(). The board comes back
// as a DFU device, and the computer reads the page's 4 KiB of RAM straight out of the chip
// (scripts/run-selftest-dfu.sh). The page is at the top of DTCM (.report in the linker script),
// away from the RAM the loader uses for itself: its stack is in the AXI SRAM.
//
// In RAM it is a marker, the text's length, and the text. All of it is in RAM as soon as it is
// put: report.cpp says why that needs care on this chip.
#pragma once

#include <string_view>

namespace board {

// Starts an empty report: the marker, and a page of zeros.
void report_clear() noexcept;

// Adds `text` to the report. What doesn't fit in the page is dropped.
void report_put(std::string_view text) noexcept;

} // namespace board
