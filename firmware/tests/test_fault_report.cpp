// The record the fault handler leaves in RAM across a restart (firmware/core/fault_report.hpp).

#include <fw/fault_report.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>

namespace {

// The registers of the example fault in packets.txt ("fault reply bus error").
constexpr fw::FaultReport kBusError{.pc = 0x08002468U,
                                    .lr = 0x080024ABU,
                                    .xpsr = 0x0100000FU,
                                    .cfsr = 0x00008200U,
                                    .hfsr = 0x40000000U,
                                    .mmfar = 0x60000000U,
                                    .bfar = 0x60000000U};

bool same(const fw::FaultReport& a, const fw::FaultReport& b) {
    return a.pc == b.pc && a.lr == b.lr && a.xpsr == b.xpsr && a.cfsr == b.cfsr &&
           a.hfsr == b.hfsr && a.mmfar == b.mmfar && a.bfar == b.bfar;
}

} // namespace

TEST_CASE("A sealed record gives back the report written into it") {
    fw::FaultRecord record{};
    fw::seal_fault(kBusError, record);
    const auto report = fw::unseal_fault(record);
    REQUIRE(report);
    CHECK(same(*report, kBusError));
}

TEST_CASE("A report of all zeros survives too: the marker and check tell it apart from empty RAM") {
    fw::FaultRecord record{};
    fw::seal_fault(fw::FaultReport{}, record);
    const auto report = fw::unseal_fault(record);
    REQUIRE(report);
    CHECK(same(*report, fw::FaultReport{}));
}

TEST_CASE("RAM of all zeros or all ones holds no report") {
    fw::FaultRecord record{};
    CHECK_FALSE(fw::unseal_fault(record));
    record.fill(0xFFFFFFFFU);
    CHECK_FALSE(fw::unseal_fault(record));
}

TEST_CASE("The marker and the check each refuse a record on their own") {
    fw::FaultRecord sealed{};
    fw::seal_fault(fw::FaultReport{}, sealed);
    const std::uint32_t marker = sealed.front();

    // Zeros with the check that zeros have, but no marker.
    fw::FaultRecord no_marker{};
    no_marker.back() = ~std::uint32_t{0};
    CHECK_FALSE(fw::unseal_fault(no_marker));

    // The marker, zeros, and the plain sum as the check: the check is the sum flipped.
    fw::FaultRecord unflipped{};
    unflipped.front() = marker;
    unflipped.back() = marker;
    CHECK_FALSE(fw::unseal_fault(unflipped));
}

TEST_CASE("A record with any one word changed holds no report") {
    for (std::size_t word = 0; word < fw::kFaultRecordWords; ++word) {
        fw::FaultRecord record{};
        fw::seal_fault(kBusError, record);
        record.at(word) ^= 0x00010000U;
        CHECK_FALSE(fw::unseal_fault(record));
    }
}

TEST_CASE("A cleared record holds no report, so a fault is reported only once") {
    fw::FaultRecord record{};
    fw::seal_fault(kBusError, record);
    fw::clear_fault(record);
    CHECK_FALSE(fw::unseal_fault(record));
}
