// The flight log's FAT32 (fw/fat32.hpp), on a card held in memory. A real file system, made by
// mkfs.fat and checked by fsck.fat, is in scripts/check-flight-log.sh.

#include <fw/fat32.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <random>
#include <span>
#include <vector>

#include "memory_card.hpp"

namespace {

using test::format;
using test::get32;
using test::MemoryCard;
using test::put32;
using test::Sector;
using test::SlowCard;
using test::Volume;

std::uint32_t fat_entry(MemoryCard& card, const Volume& v, std::uint32_t cluster, int copy = 0) {
    const auto it = card.sectors.find(v.fat_lba + (static_cast<std::uint32_t>(copy) * v.fat_size) +
                                      (cluster / 128U));
    return it == card.sectors.end()
               ? 0U
               : get32(it->second, static_cast<std::size_t>(cluster % 128U) * 4U);
}

// Whether a copy of the FAT chains `clusters` clusters from `first`, one after another, the last
// ending the chain and the next left free.
bool chained(MemoryCard& card, const Volume& v, std::uint32_t first, std::uint32_t clusters,
             int copy) {
    for (std::uint32_t c = first; c < first + clusters - 1; ++c) {
        if (fat_entry(card, v, c, copy) != c + 1) {
            return false;
        }
    }
    return fat_entry(card, v, first + clusters - 1, copy) == 0x0FFFFFFFU &&
           fat_entry(card, v, first + clusters, copy) == 0U;
}

// Sets the FAT so that `cluster` is taken: a file of one cluster.
void take(MemoryCard& card, const Volume& v, std::uint32_t cluster) {
    for (std::uint32_t copy = 0; copy < 2; ++copy) {
        Sector& s = card.sectors[v.fat_lba + (copy * v.fat_size) + (cluster / 128U)];
        put32(s, static_cast<std::size_t>(cluster % 128U) * 4U, 0x0FFFFFFFU);
    }
}

std::vector<std::uint8_t> pattern(std::size_t n, std::uint32_t seed) {
    std::mt19937 rng(seed);
    std::vector<std::uint8_t> v(n);
    for (auto& b : v) {
        b = static_cast<std::uint8_t>(rng());
    }
    return v;
}

// Buffers as the firmware has them.
struct Buffers {
    std::array<std::uint8_t, fw::kSector> sector{};
    std::array<std::uint8_t, fw::kSector> fat{};
    std::vector<std::uint8_t> ring = std::vector<std::uint8_t>(64 * fw::kSector);
    std::array<std::uint8_t, fw::kSector> meta{};
};

// Writes `bytes` as a log, `per_step` at a time, a millisecond apart, polling the writer in
// between; then ends it and polls until it is done. Returns the writer.
fw::LogFileWriter write_log(MemoryCard& card, SlowCard& slow, const fw::Fat32& fs,
                            const fw::LogPlan& plan, Buffers& b,
                            const std::vector<std::uint8_t>& bytes, std::size_t per_step = 50) {
    fw::LogFileWriter w{b.ring, b.meta};
    REQUIRE(w.prepare(card, fs, plan));
    std::uint32_t now = 1000;
    w.begin(now);
    std::size_t sent = 0;
    while (sent < bytes.size()) {
        const std::size_t n = std::min({per_step, bytes.size() - sent, w.room()});
        w.append(std::span{bytes}.subspan(sent, n));
        sent += n;
        for (int i = 0; i < 4; ++i) {
            w.poll(slow, now);
        }
        ++now;
    }
    w.end();
    for (int i = 0; i < 100'000 && w.state() != fw::LogFileWriter::State::Done; ++i) {
        w.poll(slow, now++);
    }
    REQUIRE(w.state() == fw::LogFileWriter::State::Done);
    return w;
}

// Gives the writer 20 bytes a millisecond for `ms`, polling it twice each, as the loop would.
// Returns how many it took.
std::size_t feed(fw::LogFileWriter& w, SlowCard& slow, const std::vector<std::uint8_t>& bytes,
                 std::uint32_t ms) {
    std::size_t sent = 0;
    for (std::uint32_t now = 0; now < ms; ++now) {
        const auto n = std::min<std::size_t>({20, bytes.size() - sent, w.room()});
        w.append(std::span{bytes}.subspan(sent, n));
        sent += n;
        w.poll(slow, now);
        w.poll(slow, now);
    }
    return sent;
}

std::vector<std::uint8_t> read_back(MemoryCard& card, const fw::Fat32& fs, const fw::LogFile& f,
                                    Buffers& b, std::size_t chunk = 120) {
    fw::FileReader r;
    r.open(fs, f);
    std::vector<std::uint8_t> out;
    std::vector<std::uint8_t> part(chunk);
    for (;;) {
        const auto n = r.read(card, static_cast<std::uint32_t>(out.size()), part, b.sector, b.fat);
        REQUIRE(n.has_value());
        if (*n == 0) {
            break;
        }
        out.insert(out.end(), part.begin(), part.begin() + static_cast<std::ptrdiff_t>(*n));
    }
    return out;
}

} // namespace

TEST_CASE("FAT32: a volume filling the card, or in the first partition, is found") {
    const std::uint32_t start = GENERATE(0U, 8192U);
    CAPTURE(start);
    MemoryCard card;
    const Volume v = format(card, start);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs.has_value());
    CHECK(fs->fat_lba == v.fat_lba);
    CHECK(fs->fat_size == v.fat_size);
    CHECK(fs->fat_count == 2);
    CHECK(fs->data_lba == v.data_lba);
    CHECK(fs->clusters == v.clusters);
    CHECK(fs->root_cluster == 2);
    CHECK(fs->fsinfo_lba == start + 1);
    CHECK(fs->next_free_hint == 3);
}

TEST_CASE("FAT32: not a volume: no signature, or too few clusters for FAT32") {
    MemoryCard blank;
    Buffers b;
    CHECK_FALSE(fw::fat32_mount(blank, b.sector).has_value());
    MemoryCard small;
    (void)format(small, 0, 60'000); // that many clusters makes it FAT16 by the specification
    CHECK_FALSE(fw::fat32_mount(small, b.sector).has_value());
}

TEST_CASE("FAT32: an empty card's first log is LOG00001.BFL, in a run of free clusters") {
    MemoryCard card;
    (void)format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    CHECK(fw::fat32_logs(card, *fs, {}, b.sector) == std::optional<std::size_t>{0});
    const auto plan = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan);
    CHECK(plan->number == 1);
    CHECK(plan->dir_entry == 0);
    CHECK(plan->first_cluster == 3);
    CHECK(plan->run_clusters == fw::kMostRunClusters);
}

TEST_CASE("FAT32: a run of free clusters skips taken ones and short gaps") {
    MemoryCard card;
    const Volume v = format(card);
    // Taken: 3 .. 9, then 100: a gap of 90, shorter than kLeastRunClusters, then free from 101.
    for (std::uint32_t c = 3; c <= 9; ++c) {
        take(card, v, c);
    }
    take(card, v, 100);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, 3, b.sector);
    REQUIRE(plan);
    CHECK(plan->first_cluster == 101);
    CHECK(plan->run_clusters == fw::kMostRunClusters);
}

TEST_CASE("FAT32: a log written in the background reads back whole, and the FAT and the folder "
          "match it") {
    MemoryCard card;
    const Volume v = format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan);
    SlowCard slow{card, 3};
    const auto bytes = pattern(100'003, 7); // not a whole number of sectors
    const auto w = write_log(card, slow, *fs, *plan, b, bytes);
    CHECK(w.recorded() == bytes.size());

    std::array<fw::LogFile, 4> logs{};
    REQUIRE(fw::fat32_logs(card, *fs, logs, b.sector) == std::optional<std::size_t>{1});
    CHECK(logs[0].number == 1);
    CHECK(logs[0].first_cluster == 3);
    CHECK(logs[0].size == bytes.size());
    CHECK(read_back(card, *fs, logs[0], b) == bytes);

    // The chain, in both FATs: 3 -> 4 -> ... -> last, which ends it.
    const std::uint32_t clusters = (static_cast<std::uint32_t>(bytes.size()) + 511U) / 512U;
    CHECK(w.clusters_used() == clusters);
    CHECK(chained(card, v, 3, clusters, 0));
    CHECK(chained(card, v, 3, clusters, 1));
    CHECK(fat_entry(card, v, 2, 0) == 0x0FFFFFFFU); // the top folder's, untouched
    CHECK(fat_entry(card, v, 2, 1) == 0x0FFFFFFFU);
    // FSInfo: fewer free, and the next free cluster after the log.
    const Sector& info = card.sectors[1];
    CHECK(get32(info, 488) == v.clusters - 1U - clusters);
    CHECK(get32(info, 492) == 3 + clusters);
}

TEST_CASE("FAT32: the next log follows the last, numbered one more") {
    MemoryCard card;
    (void)format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    SlowCard slow{card, 1};
    const auto first = pattern(5000, 1);
    const auto plan1 = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan1);
    const auto w1 = write_log(card, slow, *fs, *plan1, b, first);
    const auto plan2 =
        fw::fat32_plan_log(card, *fs, plan1->first_cluster + w1.clusters_used(), b.sector);
    REQUIRE(plan2);
    CHECK(plan2->number == 2);
    CHECK(plan2->dir_entry == 1);
    CHECK(plan2->first_cluster == plan1->first_cluster + w1.clusters_used());
    const auto second = pattern(3000, 2);
    (void)write_log(card, slow, *fs, *plan2, b, second);

    std::array<fw::LogFile, 4> logs{};
    REQUIRE(fw::fat32_logs(card, *fs, logs, b.sector) == std::optional<std::size_t>{2});
    CHECK(logs[1].number == 2);
    CHECK(read_back(card, *fs, logs[0], b) == first);
    CHECK(read_back(card, *fs, logs[1], b) == second);
}

TEST_CASE("FAT32: cut off mid-log, the card holds a shorter log that the FAT and folder agree "
          "on") {
    MemoryCard card;
    const Volume v = format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan);
    SlowCard slow{card, 2};
    fw::LogFileWriter w{b.ring, b.meta};
    REQUIRE(w.prepare(card, *fs, *plan));
    w.begin(0);
    const auto bytes = pattern(60'000, 3);
    const std::size_t sent = feed(w, slow, bytes, 3000); // 3 s of 20 kB/s
    // The power goes: no more polls. What the card says must be true.
    std::array<fw::LogFile, 1> logs{};
    REQUIRE(fw::fat32_logs(card, *fs, logs, b.sector) == std::optional<std::size_t>{1});
    const fw::LogFile& f = logs[0];
    CHECK(f.size > 30'000); // a record a second: two of them by 3 s
    CHECK(f.size <= sent);
    CHECK(f.size % 512 == 0);
    const auto got = read_back(card, *fs, f, b);
    CHECK(std::equal(got.begin(), got.end(), bytes.begin()));
    const std::uint32_t clusters = f.size / 512U;
    CHECK(fat_entry(card, v, f.first_cluster + clusters - 1) == 0x0FFFFFFFU);
    // FSInfo's free count was marked unknown, since it is out of date until the log ends.
    CHECK(get32(card.sectors[1], 488) == 0xFFFFFFFFU);
}

TEST_CASE("FAT32: the ring fills while the card is slow, and empties once it isn't") {
    MemoryCard card;
    (void)format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan);
    SlowCard stalled{card, 1'000'000};
    fw::LogFileWriter w{b.ring, b.meta};
    REQUIRE(w.prepare(card, *fs, *plan));
    w.begin(0);
    CHECK(w.room() == b.ring.size());
    const auto bytes = pattern(b.ring.size(), 4);
    w.append(bytes);
    w.poll(stalled, 1); // starts the first write, which never ends
    CHECK(w.room() == 0);
}

TEST_CASE("FAT32: a log stops taking bytes at the end of its run") {
    MemoryCard card;
    (void)format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    auto plan = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan);
    plan->run_clusters = 4; // 2 KiB
    fw::LogFileWriter w{b.ring, b.meta};
    REQUIRE(w.prepare(card, *fs, *plan));
    w.begin(0);
    CHECK(w.room() == 4 * 512);
    w.append(pattern(3000, 5));
    CHECK(w.taken() == 2048);
    CHECK(w.room() == 0);
}

TEST_CASE("FAT32: a log that is never begun leaves the card as it was") {
    MemoryCard card;
    (void)format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan);
    const auto before = card.sectors;
    fw::LogFileWriter w{b.ring, b.meta};
    REQUIRE(w.prepare(card, *fs, *plan));
    w.end();
    CHECK(w.state() == fw::LogFileWriter::State::Off);
    CHECK(card.sectors == before);
}
