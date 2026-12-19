// The lost-model finder's rules (fw/beacon.hpp): when the motors beep.

#include <fw/beacon.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <vector>

namespace {

struct Inputs {
    bool disarmed{true};
    bool link_ok{false};
    bool tool_talking{false};
};

// The steps (ms) from `from` up to `to` on which the beacon is due, one step a millisecond.
std::vector<std::uint32_t> beeps(fw::DshotBeacon& beacon, std::uint32_t from, std::uint32_t to,
                                 Inputs in = {}) {
    std::vector<std::uint32_t> at;
    for (std::uint32_t t = from; t < to; ++t) {
        if (beacon.due(t, in.disarmed, in.link_ok, in.tool_talking)) {
            at.push_back(t);
        }
    }
    return at;
}

} // namespace

TEST_CASE("Beacon: disarmed with the link lost, a beep every 450 ms") {
    fw::DshotBeacon beacon;
    const auto at = beeps(beacon, 6000, 8000);
    CHECK(at == std::vector<std::uint32_t>{6000, 6450, 6900, 7350, 7800});
}

TEST_CASE("Beacon: none in the first 5 s after start-up") {
    fw::DshotBeacon beacon;
    const auto at = beeps(beacon, 0, 5400);
    CHECK(at == std::vector<std::uint32_t>{5000});
}

TEST_CASE("Beacon: none with the link up, or while a tool talks") {
    fw::DshotBeacon linked;
    CHECK(beeps(linked, 6000, 9000, {.link_ok = true}).empty());
    fw::DshotBeacon bench;
    CHECK(beeps(bench, 6000, 9000, {.tool_talking = true}).empty());
    // As soon as the tool goes quiet, it starts.
    CHECK(beeps(bench, 9000, 9100) == std::vector<std::uint32_t>{9000});
}

TEST_CASE("Beacon: none while the motors run, nor for 1.2 s after") {
    // Armed until 10 s, then the link is lost; failsafe keeps the motors running for 1 s more.
    fw::DshotBeacon beacon;
    CHECK(beeps(beacon, 6000, 11000, {.disarmed = false}).empty());
    const auto at = beeps(beacon, 11000, 13000);
    REQUIRE_FALSE(at.empty());
    CHECK(at.front() == 10999 + 1200); // the motors last ran on the step at 10 999 ms
}
