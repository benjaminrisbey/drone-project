// A microSD card in memory, for the flight log's tests (test_fat32.cpp, test_flight_log.cpp):
// a FAT32 volume on it as mkfs.fat lays one out, and the same card written in the background.
#pragma once

#include <fw/fat32.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <span>
#include <vector>

namespace test {

using Sector = std::array<std::uint8_t, fw::kSector>;

// A card in memory: sectors never written read as zeros.
class MemoryCard final : public fw::SectorDevice {
public:
    bool read(std::uint32_t lba, fw::SectorBuffer out) override {
        if (reads_left == 0) {
            return false;
        }
        if (reads_left > 0) {
            --reads_left;
        }
        const auto it = sectors.find(lba);
        if (it == sectors.end()) {
            std::ranges::fill(out, std::uint8_t{0});
        } else {
            std::ranges::copy(it->second, out.begin());
        }
        ++reads;
        return true;
    }
    // Not the firmware's: it writes only in the background (SlowCard, below, ends here).
    bool write(std::uint32_t lba, std::span<const std::uint8_t> data) {
        for (std::size_t i = 0; i < data.size() / fw::kSector; ++i) {
            Sector& s = sectors[lba + static_cast<std::uint32_t>(i)];
            std::copy_n(data.begin() + static_cast<std::ptrdiff_t>(i * fw::kSector), fw::kSector,
                        s.begin());
        }
        return true;
    }
    std::map<std::uint32_t, Sector> sectors;
    int reads{};
    int reads_left{-1}; // how many more reads it answers before it fails them; -1: all
};

// The same card written in the background: busy for `polls` polls, and the data taken only when
// the write is done, so a writer that changed its buffer meanwhile would be caught. It can be
// told to fail writes: `fail_next` of them, or every `fail_every`th, each after its polls, with
// none of that write's data kept, or with its first sectors kept (`kept_of_failed`), as a card cut
// off part-way keeps them. And to refuse them (`refusing`), as a card that has stopped answering
// does; or to stall (`stalled`), when a write in flight stays busy until it is told otherwise.
class SlowCard final : public fw::AsyncSectorDevice {
public:
    explicit SlowCard(MemoryCard& card, int polls) : card_{card}, polls_{polls} {}

    bool start_write(std::uint32_t lba, std::span<const std::uint8_t> data) override {
        REQUIRE(!busy_);
        REQUIRE(data.size() % fw::kSector == 0);
        if (refusing) {
            ++refused;
            return false;
        }
        lba_ = lba;
        data_ = data;
        left_ = polls_;
        busy_ = true;
        ++writes;
        return true;
    }
    State poll() override {
        if (!busy_) {
            return State::Idle;
        }
        if (stalled || left_-- > 0) {
            return State::Busy;
        }
        busy_ = false;
        const bool its_turn = fail_every > 0 && writes % fail_every == 0;
        if (fail_next > 0 || its_turn) {
            fail_next = std::max(fail_next - 1, 0);
            ++failed;
            const std::size_t kept = std::min(kept_of_failed * fw::kSector, data_.size());
            (void)card_.write(lba_, data_.first(kept));
            return State::Failed;
        }
        (void)card_.write(lba_, data_);
        if (keep_writes) {
            written.push_back({.lba = lba_, .data = {data_.begin(), data_.end()}});
        }
        return State::Idle;
    }
    // Each write that reached the card, in order, if `keep_writes`: for a test that cuts the
    // power after every one of them.
    struct Written {
        std::uint32_t lba{};
        std::vector<std::uint8_t> data;
    };
    bool keep_writes{};
    std::vector<Written> written;
    int writes{};
    int fail_next{};              // how many of the next writes fail
    int fail_every{};             // and every write whose number this divides, if not 0
    std::size_t kept_of_failed{}; // sectors of a failed write the card kept all the same
    int failed{};
    bool refusing{};
    int refused{};
    bool stalled{};

private:
    MemoryCard& card_;
    int polls_;
    std::uint32_t lba_{};
    std::span<const std::uint8_t> data_;
    int left_{};
    bool busy_{};
};

inline void put16(Sector& s, std::size_t at, std::uint32_t v) {
    s[at] = static_cast<std::uint8_t>(v);
    s[at + 1] = static_cast<std::uint8_t>(v >> 8U);
}
inline void put32(Sector& s, std::size_t at, std::uint32_t v) {
    put16(s, at, v & 0xFFFFU);
    put16(s, at + 2, v >> 16U);
}
inline std::uint32_t get32(const Sector& s, std::size_t at) {
    return static_cast<std::uint32_t>(s[at]) | (static_cast<std::uint32_t>(s[at + 1]) << 8U) |
           (static_cast<std::uint32_t>(s[at + 2]) << 16U) |
           (static_cast<std::uint32_t>(s[at + 3]) << 24U);
}

// A small FAT32 volume, from sector `start` (with a partition table before it if `start` isn't
// 0), as mkfs.fat lays one out: two FATs, FSInfo in sector 1, the top folder in cluster 2. Its
// clusters are a sector each unless told otherwise; a real card's are 64 sectors, or more.
struct Volume {
    std::uint32_t start{};
    std::uint32_t reserved{32};
    std::uint32_t clusters{70'000};
    std::uint32_t sectors_per_cluster{1};
    std::uint32_t fat_size{};
    std::uint32_t fat_lba{};
    std::uint32_t data_lba{};
};

inline Volume format(MemoryCard& card, std::uint32_t start = 0, std::uint32_t clusters = 70'000,
                     std::uint32_t sectors_per_cluster = 1) {
    Volume v;
    v.start = start;
    v.clusters = clusters;
    v.sectors_per_cluster = sectors_per_cluster;
    v.fat_size = (((clusters + 2U) * 4U) + 511U) / 512U;
    v.fat_lba = start + v.reserved;
    v.data_lba = v.fat_lba + (2U * v.fat_size);
    const std::uint32_t total = v.reserved + (2U * v.fat_size) + (clusters * sectors_per_cluster);

    if (start != 0) {
        Sector mbr{};
        mbr[446 + 4] = 0x0C;
        put32(mbr, 446 + 8, start);
        put32(mbr, 446 + 12, total);
        mbr[510] = 0x55;
        mbr[511] = 0xAA;
        card.sectors[0] = mbr;
    }
    Sector boot{};
    boot[0] = 0xEB;
    boot[1] = 0x58;
    boot[2] = 0x90;
    put16(boot, 11, 512);
    boot[13] = static_cast<std::uint8_t>(sectors_per_cluster);
    put16(boot, 14, v.reserved);
    boot[16] = 2;
    boot[21] = 0xF8;
    put32(boot, 32, total);
    put32(boot, 36, v.fat_size);
    put32(boot, 44, 2);
    put16(boot, 48, 1);
    put16(boot, 50, 6);
    std::copy_n("FAT32   ", 8, boot.begin() + 82);
    boot[510] = 0x55;
    boot[511] = 0xAA;
    card.sectors[start] = boot;

    Sector info{};
    put32(info, 0, 0x41615252U);
    put32(info, 484, 0x61417272U);
    put32(info, 488, clusters - 1U); // all free but the top folder's
    put32(info, 492, 3);
    put32(info, 508, 0xAA550000U);
    card.sectors[start + 1] = info;

    for (std::uint32_t copy = 0; copy < 2; ++copy) {
        Sector fat{};
        put32(fat, 0, 0x0FFFFFF8U);
        put32(fat, 4, 0x0FFFFFFFU);
        put32(fat, 8, 0x0FFFFFFFU); // the top folder: one cluster
        card.sectors[v.fat_lba + (copy * v.fat_size)] = fat;
    }
    return v;
}

} // namespace test
