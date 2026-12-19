#include "report.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace {

// The page as the computer reads it: a marker, the text's length, then the text, four characters
// to a word, the first in the word's lowest byte (so in memory they are in order).
constexpr std::size_t kWords = 8192 / sizeof(std::uint32_t); // REPORT in the linker script
constexpr std::size_t kMarkerAt = 0;
constexpr std::size_t kLengthAt = 1;
constexpr std::size_t kTextAt = 2;
constexpr std::uint32_t kTextBytes = (kWords - kTextAt) * sizeof(std::uint32_t);

// "RPT1", as the bytes come out when the page is read: says the page holds a report, not
// whatever RAM powered up with.
constexpr std::uint32_t kMarker = 0x31545052U;

// In .report, which the start-up code neither copies nor clears.
//
// Every write to the page is a whole 32-bit word, and `volatile` keeps the compiler from making
// it anything else. The H743's RAM has an error-correcting code for each word, so to change one
// byte the chip must read the word, change it and write it back, and it puts that off: the write
// waits inside the chip until later ones push it through, and a restart loses any still waiting
// (ST's application note AN5342, and its FAQ "STM32 SRAM / Backup SRAM content is not preserved
// after reset"). The self-test's first run on the board lost the last two characters of its
// report that way. A whole word is written at once.
[[gnu::section(".report"), gnu::used]] std::array<volatile std::uint32_t, kWords> g_page;

} // namespace

namespace board {

void report_clear() noexcept {
    // The whole page, so that the computer never reads RAM nothing has written since power-up.
    for (std::size_t i = kLengthAt; i < g_page.size(); ++i) {
        g_page[i] = 0;
    }
    g_page[kMarkerAt] = kMarker;
}

void report_put(std::string_view text) noexcept {
    if (g_page[kMarkerAt] != kMarker || g_page[kLengthAt] > kTextBytes) {
        report_clear();
    }
    std::uint32_t length = g_page[kLengthAt];
    for (const char character : text) {
        if (length == kTextBytes) {
            break; // full: the rest is dropped
        }
        const std::size_t word = kTextAt + (length / 4U);
        const std::uint32_t shift = 8U * (length % 4U);
        const std::uint32_t byte = static_cast<unsigned char>(character);
        g_page[word] = (g_page[word] & ~(0xFFU << shift)) | (byte << shift);
        ++length;
    }
    g_page[kLengthAt] = length;
}

} // namespace board
