#include "fw/fault_report.hpp"

#include <span>

namespace fw {

namespace {

// Marks a record the fault handler wrote. Any value would do that RAM doesn't often power up as;
// this one reads "FA17C0DE" in hex.
constexpr std::uint32_t kMarker = 0xFA17C0DEU;

// The check: every word before it added up, then flipped, so that a record of all zeros (or all
// ones) can't pass by accident.
std::uint32_t check_of(std::span<const std::uint32_t> words) noexcept {
    std::uint32_t sum = 0;
    for (const std::uint32_t word : words) {
        sum += word;
    }
    return ~sum;
}

} // namespace

void seal_fault(const FaultReport& report, FaultRecord& record) noexcept {
    record = {kMarker,      report.pc,   report.lr, report.xpsr, report.cfsr, report.hfsr,
              report.mmfar, report.bfar, 0};
    record.back() = check_of(std::span{record}.first(kFaultRecordWords - 1));
}

std::optional<FaultReport> unseal_fault(const FaultRecord& record) noexcept {
    if (record.front() != kMarker ||
        record.back() != check_of(std::span{record}.first(kFaultRecordWords - 1))) {
        return std::nullopt;
    }
    return FaultReport{.pc = record[1],
                       .lr = record[2],
                       .xpsr = record[3],
                       .cfsr = record[4],
                       .hfsr = record[5],
                       .mmfar = record[6],
                       .bfar = record[7]};
}

void clear_fault(FaultRecord& record) noexcept {
    record.fill(0);
}

} // namespace fw
