// What the fault handler writes down when the program crashes (docs/firmware/index.md, "When the
// program crashes"), and how that is kept across the restart that follows.
//
// The record sits in RAM that the start-up code leaves alone (the linker script's .noinit), so a
// restart keeps it. A power cut doesn't: RAM then holds whatever it powers up with. So the record
// carries a marker and a check, and leftover RAM passes both about once in 2^64 power-ups.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace fw {

// The chip's registers at the fault, under Arm's names. The FAULT message's section of
// docs/firmware/3-settings-link.md says what each one holds.
struct FaultReport {
    std::uint32_t pc{};    // the instruction that faulted
    std::uint32_t lr{};    // where its function would have returned to
    std::uint32_t xpsr{};  // in its lowest 9 bits, what was running: 0 is the main loop
    std::uint32_t cfsr{};  // what went wrong
    std::uint32_t hfsr{};  // whether a fault of another kind was passed on to the hard fault
    std::uint32_t mmfar{}; // the address it tried to reach, if CFSR says this holds it
    std::uint32_t bfar{};  // the same, for a bus fault
};

// The record as it sits in RAM: the marker, the seven registers, then the check. A plain array,
// so that nothing runs at start-up to clear it.
inline constexpr std::size_t kFaultRecordWords = 9;
using FaultRecord = std::array<std::uint32_t, kFaultRecordWords>;

// Writes `report` into `record`, with the marker and the check.
void seal_fault(const FaultReport& report, FaultRecord& record) noexcept;

// The report in `record`, or nothing if it doesn't hold one: never written, cleared, or whatever
// RAM held after a power cut.
[[nodiscard]] std::optional<FaultReport> unseal_fault(const FaultRecord& record) noexcept;

// Empties `record`, so its report is found only once.
void clear_fault(FaultRecord& record) noexcept;

} // namespace fw
