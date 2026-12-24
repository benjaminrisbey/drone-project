// The flight log's FAT32 (fw/fat32.hpp), on a card held in memory. A real file system, made by
// mkfs.fat and checked by fsck.fat, is in scripts/check-flight-log.sh.

#include <fw/fat32.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <random>
#include <span>
#include <string>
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

// Sets `cluster`'s entry in both copies of the FAT.
void set_fat(MemoryCard& card, const Volume& v, std::uint32_t cluster, std::uint32_t entry) {
    for (std::uint32_t copy = 0; copy < 2; ++copy) {
        Sector& s = card.sectors[v.fat_lba + (copy * v.fat_size) + (cluster / 128U)];
        put32(s, static_cast<std::size_t>(cluster % 128U) * 4U, entry);
    }
}

// The sector of a cluster of the volume, whose clusters are a sector each.
Sector& cluster_sector(MemoryCard& card, const Volume& v, std::uint32_t cluster) {
    return card.sectors[v.data_lba + (cluster - 2U)];
}

// Writes entry `index` of a folder's sector: LOGnnnnn.BFL, where it starts and its size.
void put_log_entry(Sector& s, std::size_t index, std::uint32_t number, std::uint32_t first_cluster,
                   std::uint32_t size) {
    const std::size_t at = index * 32U;
    const std::string digits = std::to_string(100'000U + number).substr(1); // five, zero-filled
    const std::string name = "LOG" + digits + "BFL";
    std::ranges::copy(name, s.begin() + static_cast<std::ptrdiff_t>(at));
    s[at + 11] = 0x20;
    test::put16(s, at + 20, first_cluster >> 16U);
    test::put16(s, at + 26, first_cluster & 0xFFFFU);
    put32(s, at + 28, size);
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

// Polls the writer, a millisecond apart, until `done` says so or `most` polls have gone. Returns
// how many polls it took.
template <typename Done>
int poll_until(fw::LogFileWriter& w, SlowCard& slow, std::uint32_t& now, int most,
               const Done& done) {
    int polls = 0;
    for (; !done() && polls < most; ++polls) {
        w.poll(slow, ++now);
    }
    return polls;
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

namespace {

// Steps a finder until it is no longer Working: how many steps that took. Each must read one
// sector, and nothing is kept in the buffer from one to the next.
int find_volume(fw::VolumeFinder& finder, MemoryCard& card, Buffers& b) {
    int steps = 0;
    while (finder.state() == fw::VolumeFinder::State::Working) {
        const int before = card.reads;
        (void)finder.step(card, b.sector);
        if (card.reads_left != 0) {
            CHECK(card.reads == before + 1);
        }
        b.sector.fill(0xEE);
        REQUIRE(++steps <= 3);
    }
    return steps;
}

} // namespace

TEST_CASE("FAT32: a volume is found a sector at a time, one read a step") {
    // Two reads for a volume that fills the card (its first sector, and FSInfo's), three for one
    // in a partition. The same volume as found in one go.
    const std::uint32_t start = GENERATE(0U, 8192U);
    CAPTURE(start);
    MemoryCard card;
    (void)format(card, start);
    Buffers b;
    fw::VolumeFinder finder;
    CHECK(finder.step(card, b.sector) == fw::VolumeFinder::State::Idle); // not started
    CHECK(card.reads == 0);
    finder.start();
    CHECK(find_volume(finder, card, b) == (start == 0 ? 2 : 3));
    REQUIRE(finder.state() == fw::VolumeFinder::State::Done);
    const int reads = card.reads;
    const auto whole = fw::fat32_mount(card, b.sector);
    REQUIRE(whole);
    CHECK(finder.volume().fat_lba == whole->fat_lba);
    CHECK(finder.volume().data_lba == whole->data_lba);
    CHECK(finder.volume().clusters == whole->clusters);
    CHECK(finder.volume().fsinfo_lba == start + 1);
    CHECK(finder.volume().next_free_hint == 3);
    // Done: nothing more is read.
    card.reads = reads;
    CHECK(finder.step(card, b.sector) == fw::VolumeFinder::State::Done);
    CHECK(card.reads == reads);
}

TEST_CASE("FAT32: a finder started again keeps nothing of the last card") {
    // Not where its volume began: the next card's may begin elsewhere, or fill the card.
    Buffers b;
    fw::VolumeFinder finder;
    for (const std::uint32_t start : {8192U, 0U, 2048U}) {
        CAPTURE(start);
        MemoryCard card;
        const Volume v = format(card, start);
        finder.start();
        (void)find_volume(finder, card, b);
        REQUIRE(finder.state() == fw::VolumeFinder::State::Done);
        CHECK(finder.volume().fat_lba == v.fat_lba);
        CHECK(finder.volume().data_lba == v.data_lba);
        CHECK(finder.volume().fsinfo_lba == start + 1);
    }
}

TEST_CASE("FAT32: finding the volume fails when the card stops answering, but for FSInfo") {
    const int answered = GENERATE(0, 1, 2);
    CAPTURE(answered);
    MemoryCard card;
    (void)format(card, 8192); // in a partition: three sectors to read
    Buffers b;
    card.reads_left = answered;
    fw::VolumeFinder finder;
    finder.start();
    for (int i = 0; i < 3 && finder.state() == fw::VolumeFinder::State::Working; ++i) {
        // What the buffer holds from before is this volume's first sector: a read that failed
        // must not be taken to have fetched it.
        std::ranges::copy(card.sectors[8192], b.sector.begin());
        (void)finder.step(card, b.sector);
    }
    if (answered < 2) {
        CHECK(finder.state() == fw::VolumeFinder::State::Failed);
    } else {
        // Only FSInfo went unread: the volume is used without it, and looked through from its
        // first cluster.
        REQUIRE(finder.state() == fw::VolumeFinder::State::Done);
        CHECK(finder.volume().fsinfo_lba == 0);
        CHECK(finder.volume().next_free_hint == 2);
    }
}

TEST_CASE("FAT32: a finder that is stopped asks nothing more, and finds the card when started "
          "again") {
    MemoryCard card;
    (void)format(card, 8192);
    Buffers b;
    fw::VolumeFinder finder;
    finder.start();
    (void)finder.step(card, b.sector);
    finder.stop();
    CHECK(finder.state() == fw::VolumeFinder::State::Idle);
    const int reads = card.reads;
    CHECK(finder.step(card, b.sector) == fw::VolumeFinder::State::Idle);
    CHECK(card.reads == reads);
    finder.start();
    CHECK(find_volume(finder, card, b) == 3);
    REQUIRE(finder.state() == fw::VolumeFinder::State::Done);
    CHECK(finder.volume().fsinfo_lba == 8193);
}

TEST_CASE("FAT32: a volume whose FATs aren't kept alike is used only if the first is the one in "
          "use") {
    // The first sector's flags, at byte 40: bit 7 says only one FAT is kept up, and the low four
    // bits which. We read the first: with another in use it would be out of date, and the next
    // log put where a file already is.
    MemoryCard card;
    (void)format(card);
    Buffers b;
    Sector& boot = card.sectors[0];
    test::put16(boot, 40, 0x0080); // one FAT kept up: the first
    CHECK(fw::fat32_mount(card, b.sector).has_value());
    test::put16(boot, 40, 0x0081); // the second
    CHECK_FALSE(fw::fat32_mount(card, b.sector).has_value());
    test::put16(boot, 40, 0x0001); // kept alike: the number means nothing
    CHECK(fw::fat32_mount(card, b.sector).has_value());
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

namespace {

// Marks clusters `first` .. `last` as taken.
void take_all(MemoryCard& card, const Volume& v, std::uint32_t first, std::uint32_t last) {
    for (std::uint32_t c = first; c <= last; ++c) {
        take(card, v, c);
    }
}

} // namespace

TEST_CASE("FAT32: room far from where the looking starts is found, however much is taken first") {
    // As a card is that Betaflight has logged to: one file of 4 GiB holds its first 131 Ki
    // clusters, and the room is after it.
    MemoryCard card;
    const Volume v = format(card, 0, 200'000);
    take_all(card, v, 3, 140'000);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, 3, b.sector);
    REQUIRE(plan);
    CHECK(plan->first_cluster == 140'001);
    CHECK(plan->run_clusters == fw::kMostRunClusters);
}

TEST_CASE("FAT32: a scrap of free clusters is passed over for a run that is long enough") {
    MemoryCard card;
    const Volume v = format(card, 0, 200'000);
    // Free: 10 .. 49, shorter than kLeastRunClusters; then nothing until past 140 000.
    take_all(card, v, 3, 9);
    take_all(card, v, 50, 140'000);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, 3, b.sector);
    REQUIRE(plan);
    CHECK(plan->first_cluster == 140'001);
    CHECK(plan->run_clusters == fw::kMostRunClusters);
}

TEST_CASE("FAT32: with no run long enough on the card, the longest there is is taken") {
    // Wherever the looking starts: before them all, between them, or after the last.
    const std::uint32_t from = GENERATE(3U, 30'000U, 61'000U);
    MemoryCard card;
    const Volume v = format(card);
    // Free: 10 .. 19, 100 .. 139, and the longest, 60 000 .. 60 099.
    take_all(card, v, 3, 9);
    take_all(card, v, 20, 99);
    take_all(card, v, 140, 59'999);
    take_all(card, v, 60'100, v.clusters + 1);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, from, b.sector);
    REQUIRE(plan);
    CHECK(plan->first_cluster == 60'000);
    CHECK(plan->run_clusters == 100);
}

TEST_CASE("FAT32: a card with no cluster free has no plan, and its FAT is read through once") {
    const std::uint32_t from = GENERATE(3U, 30'000U);
    MemoryCard card;
    const Volume v = format(card);
    take_all(card, v, 3, v.clusters + 1);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    card.reads = 0;
    CHECK_FALSE(fw::fat32_plan_log(card, *fs, from, b.sector));
    // The folder's sector and its FAT entry; then every sector of the FAT, and the one the
    // looking began in a second time.
    CHECK(card.reads <= static_cast<int>(v.fat_size) + 3);
    CHECK(card.reads >= static_cast<int>(v.fat_size));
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

namespace {

// A log written onto a fresh volume of `sectors_per_cluster`, with every write that reached the
// card kept, in order. About 80 clusters a second for five seconds: so some of its records,
// which come a second apart, take the file's chain from one sector of the FAT into the next.
struct RecordedLog {
    std::map<std::uint32_t, Sector> blank; // the card's sectors before the log
    Volume volume;
    std::vector<SlowCard::Written> writes;
    std::vector<std::uint8_t> bytes;
};

RecordedLog record_a_log(std::uint32_t sectors_per_cluster) {
    RecordedLog out;
    MemoryCard card;
    out.volume = format(card, 0, 70'000, sectors_per_cluster);
    out.blank = card.sectors;
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan);
    SlowCard slow{card, 2};
    slow.keep_writes = true;
    fw::LogFileWriter w{b.ring, b.meta};
    REQUIRE(w.prepare(card, *fs, *plan));
    const std::size_t a_ms =
        (static_cast<std::size_t>(sectors_per_cluster) * fw::kSector * 80U) / 1000U;
    out.bytes = pattern(a_ms * 5000U, 5);
    w.begin(0);
    std::size_t sent = 0;
    for (std::uint32_t now = 0; now < 5000; ++now) {
        const std::size_t n = std::min({a_ms, out.bytes.size() - sent, w.room()});
        w.append(std::span{out.bytes}.subspan(sent, n));
        sent += n;
        for (int i = 0; i < 8; ++i) {
            w.poll(slow, now);
        }
    }
    w.end();
    for (std::uint32_t now = 5000; now < 50'000 && w.state() == fw::LogFileWriter::State::Ending;
         ++now) {
        w.poll(slow, now);
    }
    REQUIRE(w.state() == fw::LogFileWriter::State::Done);
    REQUIRE(sent == out.bytes.size());
    out.writes = std::move(slow.written);
    return out;
}

// How many of the first `count` clusters have an entry, in the first FAT, that leads to a
// cluster the FAT calls free.
int links_into_free(MemoryCard& card, const Volume& v, std::uint32_t count) {
    int found = 0;
    for (std::uint32_t c = 2; c < count; ++c) {
        const std::uint32_t next = fat_entry(card, v, c) & 0x0FFFFFFFU;
        if (next != 0 && next < 0x0FFFFFF8U && (fat_entry(card, v, next) & 0x0FFFFFFFU) == 0) {
            ++found;
        }
    }
    return found;
}

// How many clusters the chain from `first` has, in the first FAT, up to the one that ends it.
std::uint32_t chain_length(MemoryCard& card, const Volume& v, std::uint32_t first) {
    std::uint32_t length = 1;
    for (std::uint32_t c = first; (fat_entry(card, v, c) & 0x0FFFFFFFU) < 0x0FFFFFF8U; ++length) {
        c = fat_entry(card, v, c) & 0x0FFFFFFFU;
        REQUIRE(c >= 2);
        REQUIRE(length < 1000);
    }
    return length;
}

// What a card must say whenever the power may go: the folder's log, if it has one yet, is no
// longer than its chain of clusters, which ends; and the next log is planned clear of it.
void check_card_is_sound(MemoryCard& card, const Volume& v) {
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    std::array<fw::LogFile, 2> logs{};
    const auto count = fw::fat32_logs(card, *fs, logs, b.sector);
    REQUIRE(count);
    REQUIRE(*count <= 1);
    const auto next = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(next);
    if (*count == 0 || logs[0].size == 0) {
        return;
    }
    const std::uint32_t chain = chain_length(card, v, logs[0].first_cluster);
    CHECK(static_cast<std::uint64_t>(chain) * fs->cluster_bytes() >= logs[0].size);
    CHECK(next->first_cluster >= logs[0].first_cluster + chain);
}

// Writes the log's writes to a blank card one at a time, and looks at the card after each, as
// a power cut then would leave it. Returns how many of them left a chain leading into a free
// cluster; after the others the card must be sound.
int writes_a_cut_would_break(const RecordedLog& log) {
    MemoryCard card;
    card.sectors = log.blank;
    int broken = 0;
    for (const SlowCard::Written& write : log.writes) {
        (void)card.write(write.lba, write.data);
        if (links_into_free(card, log.volume, 600) > 0) {
            ++broken;
        } else {
            check_card_is_sound(card, log.volume);
        }
    }
    return broken;
}

// The log's writes to the first copy of the FAT, in the runs that nothing but the second
// copy's come between: each run is one record's.
std::vector<std::vector<std::uint32_t>> fat_writes_by_record(const RecordedLog& log) {
    const Volume& v = log.volume;
    std::vector<std::vector<std::uint32_t>> records(1);
    for (const SlowCard::Written& write : log.writes) {
        if (write.lba >= v.fat_lba && write.lba < v.fat_lba + v.fat_size) {
            records.back().push_back(write.lba);
        } else if (write.lba < v.fat_lba || write.lba >= v.data_lba) {
            records.emplace_back(); // the folder's or FSInfo's sector, or data: the record's end
        }
    }
    return records;
}

// Feeds a writer a log's 37 bytes a millisecond for `ms`, polling it `polls_a_ms` times each.
// Returns what the folder said the file's size was after each whole second.
std::vector<std::uint32_t> feed_a_log(fw::LogFileWriter& w, SlowCard& slow, std::uint32_t ms,
                                      int polls_a_ms) {
    const std::array<std::uint8_t, 37> frame{};
    std::vector<std::uint32_t> recorded;
    for (std::uint32_t now = 0; now < ms; ++now) {
        if (w.room() >= frame.size()) {
            w.append(frame);
        }
        for (int i = 0; i < polls_a_ms; ++i) {
            w.poll(slow, now);
        }
        if ((now + 1) % 1000 == 0) {
            recorded.push_back(w.recorded());
        }
    }
    return recorded;
}

} // namespace

TEST_CASE("FAT32: with the power cut after any one write, no chain leads into a free cluster") {
    // A record that takes the chain into the FAT's next sector writes two sectors of each
    // copy. Whichever goes first, the power can go between them. Written lowest first, a cut
    // after any of 6 of each of these logs' writes left the file leading into free clusters.
    const std::uint32_t sectors_per_cluster = GENERATE(1U, 8U, 64U);
    CAPTURE(sectors_per_cluster);
    const RecordedLog log = record_a_log(sectors_per_cluster);
    // Or no record went from one sector of the FAT into the next, and this checks nothing.
    const auto wrote_second_sector = [&log](const SlowCard::Written& write) {
        return write.lba == log.volume.fat_lba + 1;
    };
    REQUIRE(std::ranges::any_of(log.writes, wrote_second_sector));
    CHECK(writes_a_cut_would_break(log) == 0);
}

TEST_CASE("FAT32: a log written through records that cross FAT sectors reads back whole") {
    const RecordedLog log = record_a_log(1);
    MemoryCard card;
    card.sectors = log.blank;
    for (const SlowCard::Written& write : log.writes) {
        (void)card.write(write.lba, write.data);
    }
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    std::array<fw::LogFile, 1> logs{};
    REQUIRE(fw::fat32_logs(card, *fs, logs, b.sector) == std::optional<std::size_t>{1});
    CHECK(logs[0].size == log.bytes.size());
    CHECK(read_back(card, *fs, logs[0], b, 4096) == log.bytes);
    const auto clusters = static_cast<std::uint32_t>((log.bytes.size() + 511U) / 512U);
    CHECK(chained(card, log.volume, logs[0].first_cluster, clusters, 0));
    CHECK(chained(card, log.volume, logs[0].first_cluster, clusters, 1));
}

TEST_CASE("FAT32: a record's FAT sectors are written from the highest down") {
    const RecordedLog log = record_a_log(1);
    int of_two_or_more = 0;
    for (const auto& record : fat_writes_by_record(log)) {
        CHECK(std::ranges::is_sorted(record, std::greater<>{}));
        of_two_or_more += record.size() >= 2 ? 1 : 0;
    }
    CHECK(of_two_or_more >= 3); // 80 clusters a second, 128 to a sector, for five seconds
}

TEST_CASE("FAT32: each FAT sector's second copy is written straight after its first") {
    const RecordedLog log = record_a_log(1);
    const Volume& v = log.volume;
    int first_copies = 0;
    for (std::size_t k = 0; k + 1 < log.writes.size(); ++k) {
        const std::uint32_t lba = log.writes[k].lba;
        if (lba >= v.fat_lba && lba < v.fat_lba + v.fat_size) {
            ++first_copies;
            CHECK(log.writes[k + 1].lba == lba + v.fat_size);
        }
    }
    CHECK(first_copies > 5);
}

TEST_CASE("FAT32: a card slow enough to always have data waiting still gets its records") {
    // A quarter of a second for every write, which is the most SD allows one: 16 sectors of a
    // log come in 0.22 s, so there is a write's worth waiting whenever one ends. Data first, the
    // folder went on saying 0 bytes for as long as the log ran.
    MemoryCard card;
    (void)format(card, 0, 70'000, 64); // 32 KiB clusters, as a real card's
    Buffers b;
    std::vector<std::uint8_t> ring(256 * fw::kSector); // the firmware's: 128 KiB
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan);
    constexpr int kPollsAMs = 8;
    SlowCard slow{card, 250 * kPollsAMs};
    fw::LogFileWriter w{ring, b.meta};
    REQUIRE(w.prepare(card, *fs, *plan));
    w.begin(0);
    const std::vector<std::uint32_t> recorded = feed_a_log(w, slow, 20'000, kPollsAMs);
    // The folder's entry follows what was taken, a few seconds behind: the ring's three and a
    // half, and the time a record and a write take on such a card.
    REQUIRE(recorded.size() == 20);
    CHECK(recorded[9] > 100'000);
    CHECK(recorded[19] > recorded[9] + 100'000);
    CHECK(w.taken() - w.recorded() < ring.size() + (std::size_t{3} * 37'000U));
    // And what the folder says is on the card: its size is the entry's.
    std::array<fw::LogFile, 1> logs{};
    REQUIRE(fw::fat32_logs(card, *fs, logs, b.sector) == std::optional<std::size_t>{1});
    CHECK(logs[0].size == w.recorded());
}

TEST_CASE("FAT32: with nothing new on the card, no record is written") {
    // A record that says what the last one said would only keep the card from the data.
    MemoryCard card;
    (void)format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan);
    SlowCard slow{card, 2};
    fw::LogFileWriter w{b.ring, b.meta};
    REQUIRE(w.prepare(card, *fs, *plan));
    w.begin(0);
    const auto bytes = pattern(3 * fw::kSector, 9);
    w.append(bytes);
    std::uint32_t now = 0;
    for (; now < 3000; ++now) {
        w.poll(slow, now);
    }
    REQUIRE(w.recorded() == bytes.size()); // on the card, and the folder says so
    const int writes = slow.writes;
    for (; now < 8000; ++now) {
        w.poll(slow, now);
    }
    CHECK(slow.writes == writes);
}

TEST_CASE("FAT32: the ring fills while the card is slow, and empties once it isn't") {
    MemoryCard card;
    (void)format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan);
    // A card that takes a second over every write, at the loop's poll a millisecond.
    constexpr int kWritePolls = 1000;
    SlowCard slow{card, kWritePolls};
    fw::LogFileWriter w{b.ring, b.meta};
    REQUIRE(w.prepare(card, *fs, *plan));
    w.begin(0);
    CHECK(w.room() == b.ring.size());
    const auto bytes = pattern(b.ring.size(), 4);
    w.append(bytes);
    std::uint32_t now = 1;
    w.poll(slow, now); // starts the first write
    CHECK(w.room() == 0);
    // No room comes back until the card has finished that write.
    constexpr int kMostPolls = 1000 * kWritePolls;
    CHECK(poll_until(w, slow, now, kMostPolls, [&] { return w.room() > 0; }) > kWritePolls);
    // Then all of it does, as the writes go on.
    (void)poll_until(w, slow, now, kMostPolls, [&] { return w.room() == b.ring.size(); });
    CHECK(w.room() == b.ring.size());
    // And what the ring held is on the card, every byte.
    w.end();
    const auto ended = [&] { return w.state() == fw::LogFileWriter::State::Done; };
    (void)poll_until(w, slow, now, kMostPolls, ended);
    REQUIRE(ended());
    std::array<fw::LogFile, 1> logs{};
    REQUIRE(fw::fat32_logs(card, *fs, logs, b.sector) == std::optional<std::size_t>{1});
    CHECK(read_back(card, *fs, logs[0], b) == bytes);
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
    CHECK(w.file_room() == 4 * 512);
    w.append(pattern(3000, 5));
    CHECK(w.taken() == 2048);
    CHECK(w.room() == 0);
    CHECK(w.file_room() == 0);
}

TEST_CASE("FAT32: the room a file has left is its run's, whatever the ring holds, and only while "
          "it is being written") {
    MemoryCard card;
    (void)format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, fs->next_free_hint, b.sector);
    REQUIRE(plan);
    fw::LogFileWriter w{b.ring, b.meta};
    CHECK(w.file_room() == 0);
    REQUIRE(w.prepare(card, *fs, *plan));
    CHECK(w.file_room() == 0); // ready, not begun
    w.begin(0);
    const std::uint64_t whole = std::uint64_t{fw::kMostRunClusters} * fs->cluster_bytes();
    CHECK(w.file_room() == whole);
    // The ring fills, with no card taking it: the file's room is still what the run has left.
    w.append(pattern(b.ring.size() + 100, 6));
    CHECK(w.room() == 0);
    CHECK(w.file_room() == whole - b.ring.size());
    w.end();
    CHECK(w.file_room() == 0);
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

// Sixteen logs fill the folder's first cluster; it goes on in cluster 3 with a seventeenth.
Volume format_with_seventeen_logs(MemoryCard& card) {
    const Volume v = format(card);
    for (std::uint32_t n = 1; n <= 16; ++n) {
        put_log_entry(cluster_sector(card, v, 2), n - 1, n, 100 + n, 1000 + n);
    }
    put_log_entry(cluster_sector(card, v, 3), 0, 17, 117, 1017);
    set_fat(card, v, 2, 3);
    set_fat(card, v, 3, 0x0FFFFFFFU);
    return v;
}

TEST_CASE("FAT32: a log is found by its number in one pass, in a folder of more than one cluster") {
    MemoryCard card;
    (void)format_with_seventeen_logs(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    CHECK(fw::fat32_logs(card, *fs, {}, b.sector) == std::optional<std::size_t>{17});
    card.reads = 0;
    const auto found = fw::fat32_find_log(card, *fs, 17, b.sector);
    REQUIRE(found);
    CHECK(found->number == 17);
    CHECK(found->first_cluster == 117);
    CHECK(found->size == 1017);
    CHECK(card.reads == 3); // the folder's two sectors, and the FAT's between them
    CHECK_FALSE(fw::fat32_find_log(card, *fs, 18, b.sector).has_value());
}

TEST_CASE("FAT32: the next log's entry is found in a folder's second cluster") {
    MemoryCard card;
    const Volume v = format_with_seventeen_logs(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    const auto plan = fw::fat32_plan_log(card, *fs, 200, b.sector);
    REQUIRE(plan);
    CHECK(plan->number == 18);
    CHECK(plan->dir_lba == v.data_lba + 1); // cluster 3's sector
    CHECK(plan->dir_entry == 1);
}

TEST_CASE("FAT32: a folder whose clusters lead back into themselves is given up on") {
    MemoryCard card;
    const Volume v = format(card);
    // A full sector of logs with no end, and a FAT that says the folder goes on in itself.
    for (std::uint32_t n = 1; n <= 16; ++n) {
        put_log_entry(cluster_sector(card, v, 2), n - 1, n, 100 + n, 1000);
    }
    set_fat(card, v, 2, 2);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    // Each of the folder's sectors, up to the longest a folder can be, and the FAT's after each.
    const int most_reads = static_cast<int>(2U * fw::kMostFolderSectors);

    card.reads = 0;
    std::array<fw::LogFile, 4> logs{};
    CHECK_FALSE(fw::fat32_logs(card, *fs, logs, b.sector).has_value());
    CHECK(card.reads <= most_reads);

    card.reads = 0;
    CHECK_FALSE(fw::fat32_find_log(card, *fs, 99, b.sector).has_value());
    CHECK(card.reads <= most_reads);

    card.reads = 0;
    CHECK_FALSE(fw::fat32_plan_log(card, *fs, 3, b.sector).has_value());
    CHECK(card.reads <= most_reads);
}

TEST_CASE("FAT32: not a volume: sizes that can't be right") {
    Buffers b;
    SECTION("two FATs too big to count in 32 bits") {
        MemoryCard card;
        (void)format(card);
        put32(card.sectors[0], 36, 0x8000'0000U); // twice this wraps to nothing
        CHECK_FALSE(fw::fat32_mount(card, b.sector).has_value());
    }
    SECTION("more clusters than a FAT's entries can number") {
        MemoryCard card;
        (void)format(card);
        const std::uint32_t fat_size = 0x20'0000U; // entries for 2^28 clusters
        const std::uint32_t clusters = 0x0FFF'FFF8U;
        put32(card.sectors[0], 36, fat_size);
        put32(card.sectors[0], 32, 32U + (2U * fat_size) + clusters);
        CHECK_FALSE(fw::fat32_mount(card, b.sector).has_value());
    }
    SECTION("a partition that ends past the last sector a card can have") {
        MemoryCard card;
        (void)format(card, 8192);
        put32(card.sectors[8192], 32, 0xFFFF'F000U);
        CHECK_FALSE(fw::fat32_mount(card, b.sector).has_value());
    }
}

TEST_CASE("FAT32: a file that can't be right for the volume is an error, not a longer read") {
    MemoryCard card;
    const Volume v = format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    std::array<std::uint8_t, 120> out{};
    fw::FileReader r;

    SECTION("a size of more clusters than the volume has") {
        r.open(*fs, {.number = 1, .first_cluster = 3, .size = 0xFFFF'FFFFU});
        card.reads = 0;
        CHECK_FALSE(r.read(card, v.clusters * 512U, out, b.sector, b.fat).has_value());
        CHECK(card.reads == 0);
    }
    SECTION("a first cluster that isn't one of the volume's") {
        const std::uint32_t first = GENERATE(0U, 1U, 70'002U, 0x0FFF'FFFFU);
        CAPTURE(first);
        r.open(*fs, {.number = 1, .first_cluster = first, .size = 2000});
        card.reads = 0;
        CHECK_FALSE(r.read(card, 0, out, b.sector, b.fat).has_value());
        CHECK_FALSE(r.read(card, 600, out, b.sector, b.fat).has_value()); // in its second cluster
        CHECK(card.reads == 0);
    }
    SECTION("a chain that leads back into itself is followed no further than the size says") {
        set_fat(card, v, 3, 4);
        set_fat(card, v, 4, 3);
        r.open(*fs, {.number = 1, .first_cluster = 3, .size = 100U * 512U});
        card.reads = 0;
        CHECK(r.read(card, 99U * 512U, out, b.sector, b.fat) == std::optional<std::size_t>{120});
        CHECK(card.reads == 2); // the one FAT sector both clusters are in, and the data's
    }
}

TEST_CASE("FAT32: one read follows a chain no further than kMostChainSteps") {
    // Following a chain inside one FAT sector reads nothing, so nothing that limits reading
    // limits it. With a chain that leads back into itself and a size of the whole volume, that
    // was 70 000 steps here in one call, and on a real card millions: long enough to starve
    // the watchdog.
    MemoryCard card;
    const Volume v = format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    std::array<std::uint8_t, 120> out{};
    fw::FileReader r;
    set_fat(card, v, 3, 4);
    set_fat(card, v, 4, 3);
    const std::uint32_t far = 50'000;
    r.open(*fs, {.number = 1, .first_cluster = 3, .size = (far + 1U) * 512U});
    card.reads = 0;
    CHECK_FALSE(r.read(card, far * 512U, out, b.sector, b.fat).has_value());
    CHECK(card.reads == 1); // the FAT sector: it didn't get as far as any data
    // Asking again goes on from where that stopped, the limit's worth further each time.
    std::uint32_t asked = 1;
    while (!r.read(card, far * 512U, out, b.sector, b.fat).has_value()) {
        REQUIRE(++asked < 100);
    }
    CHECK(asked + 1 == (far / fw::FileReader::kMostChainSteps) + 1U);
    CHECK(card.reads == 2);
}

TEST_CASE("FAT32: a read from kMostChainSteps along a whole chain is still one call") {
    MemoryCard card;
    const Volume v = format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    std::array<std::uint8_t, 120> out{};
    const std::uint32_t far = fw::FileReader::kMostChainSteps;
    for (std::uint32_t c = 3; c < 3 + far; ++c) {
        set_fat(card, v, c, c + 1);
    }
    set_fat(card, v, 3 + far, 0x0FFFFFFFU);
    fw::FileReader r;
    r.open(*fs, {.number = 1, .first_cluster = 3, .size = (far + 1U) * 512U});
    CHECK(r.read(card, far * 512U, out, b.sector, b.fat) == std::optional<std::size_t>{120});
}

TEST_CASE("FAT32: when the card stops answering, a read fails and the next goes on from there") {
    MemoryCard card;
    const Volume v = format(card);
    // A file of clusters far apart, so that each step along its chain reads another FAT sector.
    const std::array<std::uint32_t, 4> chain{3, 1000, 2000, 3000};
    for (std::size_t i = 0; i < chain.size(); ++i) {
        set_fat(card, v, chain[i], i + 1 < chain.size() ? chain[i + 1] : 0x0FFFFFFFU);
    }
    cluster_sector(card, v, 3000)[0] = 0xAB;
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    fw::FileReader r;
    r.open(*fs, {.number = 1, .first_cluster = 3, .size = 4U * 512U});
    std::array<std::uint8_t, 1> out{};

    card.reads_left = 2; // enough for two steps of the chain, not for the third
    CHECK_FALSE(r.read(card, 3U * 512U, out, b.sector, b.fat).has_value());
    card.reads_left = 2; // the third step, and the data: the first two aren't read again
    CHECK(r.read(card, 3U * 512U, out, b.sector, b.fat) == std::optional<std::size_t>{1});
    CHECK(out[0] == 0xAB);
}

bool same_plan(const fw::LogPlan& a, const fw::LogPlan& b) {
    return a.number == b.number && a.dir_lba == b.dir_lba && a.dir_entry == b.dir_entry &&
           a.first_cluster == b.first_cluster && a.run_clusters == b.run_clusters;
}

// Steps a planner until it stops working, scribbling on its buffer between steps as something
// else using the buffer would. Returns the most sectors any one step read.
int step_to_the_end(fw::LogPlanner& planner, MemoryCard& card, Buffers& b) {
    int most = 0;
    for (int steps = 0; steps < 10'000 && planner.state() == fw::LogPlanner::State::Working;
         ++steps) {
        card.reads = 0;
        (void)planner.step(card, b.sector);
        most = std::max(most, card.reads);
        b.sector.fill(0xEE);
    }
    return most;
}

// A card with log 41 in its folder, clusters 3 to 9 and 100 taken, and so the next log's plan:
// number 42, from cluster 101.
struct Taken {
    MemoryCard card;
    Buffers b;
    fw::Fat32 fs{};

    Taken() {
        const Volume v = format(card);
        put_log_entry(cluster_sector(card, v, 2), 0, 41, 3, 512);
        for (std::uint32_t c = 3; c <= 9; ++c) {
            take(card, v, c);
        }
        take(card, v, 100);
        fs = fw::fat32_mount(card, b.sector).value();
    }
};

TEST_CASE("FAT32: a log planned a sector at a time is the same plan, one read a step") {
    Taken t;
    const auto whole = fw::fat32_plan_log(t.card, t.fs, 3, t.b.sector);
    REQUIRE(whole);
    CHECK(whole->number == 42);
    CHECK(whole->first_cluster == 101);

    fw::LogPlanner planner;
    planner.start(t.fs, 3);
    CHECK(step_to_the_end(planner, t.card, t.b) == 1);
    REQUIRE(planner.state() == fw::LogPlanner::State::Done);
    CHECK(same_plan(planner.plan(), *whole));
}

TEST_CASE("FAT32: a planner reads nothing before it is started, or once it is done") {
    Taken t;
    fw::LogPlanner planner;
    CHECK(planner.step(t.card, t.b.sector) == fw::LogPlanner::State::Idle);
    planner.start(t.fs, 3);
    (void)step_to_the_end(planner, t.card, t.b);
    t.card.reads = 0;
    CHECK(planner.step(t.card, t.b.sector) == fw::LogPlanner::State::Done);
    CHECK(t.card.reads == 0);
}

TEST_CASE("FAT32: planning fails, and stays failed, when the card stops answering") {
    const int answered = GENERATE(0, 1, 5);
    CAPTURE(answered);
    MemoryCard card;
    (void)format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    fw::LogPlanner planner;
    planner.start(*fs, fs->next_free_hint);
    card.reads_left = answered;
    for (int i = 0; i < 100 && planner.state() == fw::LogPlanner::State::Working; ++i) {
        (void)planner.step(card, b.sector);
    }
    CHECK(planner.state() == fw::LogPlanner::State::Failed);
    card.reads_left = -1;
    CHECK(planner.step(card, b.sector) == fw::LogPlanner::State::Failed);
}

// A formatted card, its volume and its first log's plan.
struct Planned {
    MemoryCard card;
    Buffers b;
    fw::Fat32 fs{};
    fw::LogPlan plan{};

    Planned() {
        (void)format(card);
        fs = fw::fat32_mount(card, b.sector).value();
        plan = fw::fat32_plan_log(card, fs, fs.next_free_hint, b.sector).value();
    }
};

TEST_CASE("FAT32: a log is got ready a sector at a time: four sectors, one a step") {
    Planned p;
    fw::LogFileWriter w{p.b.ring, p.b.meta};
    w.start_prepare(p.fs, p.plan);
    for (int step = 0; step < 4; ++step) {
        CHECK(w.state() == fw::LogFileWriter::State::Preparing);
        p.card.reads = 0;
        w.prepare_step(p.card);
        CHECK(p.card.reads == 1);
    }
    CHECK(w.state() == fw::LogFileWriter::State::Ready);
    p.card.reads = 0;
    w.prepare_step(p.card); // ready: nothing more to read
    CHECK(p.card.reads == 0);
}

TEST_CASE("FAT32: a log isn't got ready if the card stops answering, or its plan has no clusters") {
    Planned p;
    fw::LogFileWriter w{p.b.ring, p.b.meta};
    w.start_prepare(p.fs, p.plan);
    p.card.reads_left = 1;
    w.prepare_step(p.card);
    CHECK(w.state() == fw::LogFileWriter::State::Preparing);
    w.prepare_step(p.card);
    CHECK(w.state() == fw::LogFileWriter::State::Off);

    p.card.reads_left = -1;
    fw::LogPlan none = p.plan;
    none.run_clusters = 0;
    w.start_prepare(p.fs, none);
    CHECK(w.state() == fw::LogFileWriter::State::Off);
    CHECK_FALSE(w.prepare(p.card, p.fs, none));
}

TEST_CASE("FAT32: a log that was ready is given up when its card goes, with nothing written") {
    Planned p;
    SlowCard slow{p.card, 1};
    fw::LogFileWriter w{p.b.ring, p.b.meta};
    w.start_prepare(p.fs, p.plan);
    w.abandon(); // while it was being got ready
    CHECK(w.state() == fw::LogFileWriter::State::Off);
    REQUIRE(w.prepare(p.card, p.fs, p.plan));
    w.abandon(); // and once ready
    CHECK(w.state() == fw::LogFileWriter::State::Off);
    w.poll(slow, 0);
    CHECK(slow.writes == 0);
    std::array<fw::LogFile, 1> logs{};
    CHECK(fw::fat32_logs(p.card, p.fs, logs, p.b.sector) == std::optional<std::size_t>{0});
    // The same writer takes the next card's plan.
    REQUIRE(w.prepare(p.card, p.fs, p.plan));
    CHECK(w.state() == fw::LogFileWriter::State::Ready);
}

TEST_CASE("FAT32: a log being written isn't given up that way: it ends, or fails, by itself") {
    Planned p;
    fw::LogFileWriter w{p.b.ring, p.b.meta};
    REQUIRE(w.prepare(p.card, p.fs, p.plan));
    w.begin(0);
    w.abandon();
    CHECK(w.state() == fw::LogFileWriter::State::Logging);
    w.end();
    w.abandon();
    CHECK(w.state() == fw::LogFileWriter::State::Ending);
}

TEST_CASE("FAT32: a planner that is stopped asks nothing more of the card") {
    MemoryCard card;
    (void)format(card);
    Buffers b;
    const auto fs = fw::fat32_mount(card, b.sector);
    REQUIRE(fs);
    fw::LogPlanner planner;
    planner.start(*fs, 3);
    REQUIRE(planner.step(card, b.sector) == fw::LogPlanner::State::Working);
    planner.stop();
    CHECK(planner.state() == fw::LogPlanner::State::Idle);
    card.reads = 0;
    CHECK(planner.step(card, b.sector) == fw::LogPlanner::State::Idle);
    CHECK(card.reads == 0);
    // And it plans again when asked.
    planner.start(*fs, 3);
    CHECK(planner.state() == fw::LogPlanner::State::Working);
}

TEST_CASE("FAT32: closing a finished log makes room for the next, and only a finished one") {
    Planned p;
    fw::LogFileWriter ready{p.b.ring, p.b.meta};
    REQUIRE(ready.prepare(p.card, p.fs, p.plan));
    ready.close();
    CHECK(ready.state() == fw::LogFileWriter::State::Ready);

    SlowCard slow{p.card, 1};
    auto w = write_log(p.card, slow, p.fs, p.plan, p.b, pattern(3000, 9));
    REQUIRE(w.state() == fw::LogFileWriter::State::Done);
    w.close();
    CHECK(w.state() == fw::LogFileWriter::State::Off);
    CHECK(w.clusters_used() == 6); // still known, for where the next log goes
}

namespace {

// write_log(), but with a card that may fail: stops when the log is done or has failed, and
// reports how many of `bytes` the writer took.
struct Written {
    fw::LogFileWriter writer;
    std::size_t taken{};
};

Written write_what_it_can(Planned& p, SlowCard& slow, const std::vector<std::uint8_t>& bytes,
                          const fw::LogPlan& plan) {
    using State = fw::LogFileWriter::State;
    Written out{.writer = fw::LogFileWriter{p.b.ring, p.b.meta}};
    fw::LogFileWriter& w = out.writer;
    REQUIRE(w.prepare(p.card, p.fs, plan));
    std::uint32_t now = 1000;
    w.begin(now);
    // 50 bytes a millisecond, as a flight's log comes, and whatever doesn't fit is left out.
    for (std::size_t at = 0; at < bytes.size() && w.state() == State::Logging; at += 50) {
        const std::size_t n = std::min<std::size_t>(50, bytes.size() - at);
        if (w.room() >= n) {
            w.append(std::span{bytes}.subspan(at, n));
            out.taken += n;
        }
        for (int i = 0; i < 4; ++i) {
            w.poll(slow, now);
        }
        ++now;
    }
    w.end();
    for (int i = 0; i < 100'000 && w.state() == State::Ending; ++i) {
        w.poll(slow, now++);
    }
    return out;
}

} // namespace

TEST_CASE("FAT32: a write the card doesn't take is sent again, and the log is whole") {
    Planned p;
    SlowCard slow{p.card, 2};
    slow.fail_next = 1; // the very first write: the log's first sectors
    const auto bytes = pattern(40'000, 21);
    const Written log = write_what_it_can(p, slow, bytes, p.plan);
    REQUIRE(log.writer.state() == fw::LogFileWriter::State::Done);
    CHECK(log.taken == bytes.size());
    CHECK(slow.failed == 1);
    CHECK(log.writer.retries() == 1);

    std::array<fw::LogFile, 2> logs{};
    REQUIRE(fw::fat32_logs(p.card, p.fs, logs, p.b.sector) == std::optional<std::size_t>{1});
    CHECK(logs[0].size == bytes.size());
    CHECK(read_back(p.card, p.fs, logs[0], p.b) == bytes);
}

TEST_CASE("FAT32: a failed write that left its first sectors on the card is sent again whole") {
    Planned p;
    SlowCard slow{p.card, 2};
    slow.fail_next = 1;
    slow.kept_of_failed = 5; // the card stored five sectors of it, then gave up
    const auto bytes = pattern(40'000, 22);
    const Written log = write_what_it_can(p, slow, bytes, p.plan);
    REQUIRE(log.writer.state() == fw::LogFileWriter::State::Done);
    std::array<fw::LogFile, 2> logs{};
    REQUIRE(fw::fat32_logs(p.card, p.fs, logs, p.b.sector) == std::optional<std::size_t>{1});
    CHECK(read_back(p.card, p.fs, logs[0], p.b) == bytes);
}

TEST_CASE("FAT32: with every third write failing, the log, the FAT and the folder still agree") {
    // Every third write, so the log's bytes, both copies of the FAT, the folder and FSInfo
    // each have writes that fail.
    Planned p;
    SlowCard slow{p.card, 1};
    slow.fail_every = 3;
    const auto bytes = pattern(150'000, 23); // three seconds: three records and the last
    const Written log = write_what_it_can(p, slow, bytes, p.plan);
    REQUIRE(log.writer.state() == fw::LogFileWriter::State::Done);
    CHECK(log.taken == bytes.size());
    CHECK(slow.failed >= 5);
    CHECK(log.writer.retries() == static_cast<std::uint32_t>(slow.failed));

    std::array<fw::LogFile, 2> logs{};
    REQUIRE(fw::fat32_logs(p.card, p.fs, logs, p.b.sector) == std::optional<std::size_t>{1});
    CHECK(logs[0].size == bytes.size());
    CHECK(read_back(p.card, p.fs, logs[0], p.b) == bytes);
    CHECK(log.writer.clusters_used() == (bytes.size() + 511U) / 512U);
}

TEST_CASE("FAT32: three failures in a row are got over, and a good write starts the count again") {
    Planned p;
    SlowCard slow{p.card, 1};
    fw::LogFileWriter w{p.b.ring, p.b.meta};
    REQUIRE(w.prepare(p.card, p.fs, p.plan));
    w.begin(0);
    const auto bytes = pattern(60 * fw::kSector, 24);
    std::uint32_t now = 0;
    const auto run = [&](int polls) {
        for (int i = 0; i < polls; ++i) {
            w.poll(slow, now++);
        }
    };

    w.append(std::span{bytes}.first(20 * fw::kSector));
    slow.fail_next = 3;
    run(50);
    CHECK(slow.failed == 3);
    CHECK(w.state() == fw::LogFileWriter::State::Logging);
    CHECK(w.retries() == 3);

    // Three more, after one that worked: still not too many in a row.
    w.append(std::span{bytes}.subspan(20 * fw::kSector, 20 * fw::kSector));
    slow.fail_next = 3;
    run(50);
    CHECK(slow.failed == 6);
    CHECK(w.state() == fw::LogFileWriter::State::Logging);
    CHECK(w.retries() == 6);
}

namespace {

// A log that went well for two seconds, so that the FAT and the folder have recorded part of
// it, and then had every write fail until it was given up. `bytes` is what it was fed.
fw::LogFileWriter failed_log(Planned& p, SlowCard& slow, const std::vector<std::uint8_t>& bytes) {
    fw::LogFileWriter w{p.b.ring, p.b.meta};
    REQUIRE(w.prepare(p.card, p.fs, p.plan));
    w.begin(0);
    const std::size_t sent = feed(w, slow, bytes, 2000);
    REQUIRE(w.state() == fw::LogFileWriter::State::Logging);
    REQUIRE(w.recorded() > 0);

    slow.fail_next = 100;
    std::uint32_t now = 2000;
    for (std::size_t at = sent; w.state() == fw::LogFileWriter::State::Logging; at += 20) {
        REQUIRE(at + 20 <= bytes.size());
        w.append(std::span{bytes}.subspan(at, 20));
        w.poll(slow, now++);
    }
    slow.fail_next = 0;
    return w;
}

} // namespace

TEST_CASE("FAT32: after four failures in a row the log has failed, and the card is left alone") {
    Planned p;
    SlowCard slow{p.card, 1};
    fw::LogFileWriter w = failed_log(p, slow, pattern(150'000, 25));
    CHECK(w.state() == fw::LogFileWriter::State::Failed);
    CHECK(slow.failed == 4); // the write, and it sent again three times
    CHECK(w.retries() == 3);
    CHECK(w.room() == 0);

    // Nothing more is asked of the card.
    const int writes = slow.writes;
    for (std::uint32_t now = 5000; now < 5100; ++now) {
        w.poll(slow, now);
    }
    w.end();
    w.poll(slow, 5100);
    CHECK(slow.writes == writes);
    CHECK(w.state() == fw::LogFileWriter::State::Failed);
}

TEST_CASE("FAT32: a log that failed is a shorter log that the FAT and the folder agree on") {
    Planned p;
    SlowCard slow{p.card, 1};
    const auto bytes = pattern(150'000, 25);
    const fw::LogFileWriter w = failed_log(p, slow, bytes);

    std::array<fw::LogFile, 2> logs{};
    REQUIRE(fw::fat32_logs(p.card, p.fs, logs, p.b.sector) == std::optional<std::size_t>{1});
    CHECK(logs[0].size == w.recorded());
    CHECK(logs[0].size > 15'000);
    const auto got = read_back(p.card, p.fs, logs[0], p.b);
    REQUIRE(got.size() == logs[0].size);
    CHECK(std::equal(got.begin(), got.end(), bytes.begin()));
}

TEST_CASE("FAT32: a card that takes no write at all fails the log, at once") {
    Planned p;
    SlowCard slow{p.card, 1};
    slow.refusing = true;
    fw::LogFileWriter w{p.b.ring, p.b.meta};
    REQUIRE(w.prepare(p.card, p.fs, p.plan));
    w.begin(0);
    w.append(pattern(20 * fw::kSector, 26));
    for (std::uint32_t now = 0; now < 10; ++now) {
        w.poll(slow, now);
    }
    CHECK(w.state() == fw::LogFileWriter::State::Failed);
    CHECK(slow.refused == 4);
}

TEST_CASE("FAT32: after a log that failed, the next is got ready past it, and is whole") {
    Planned p;
    SlowCard slow{p.card, 1};
    const auto first = pattern(150'000, 27);
    fw::LogFileWriter w = failed_log(p, slow, first);
    const std::uint32_t kept = w.recorded();

    // As the firmware's loop does once disarmed: closed, and the next planned after it.
    const std::uint32_t from = p.plan.first_cluster + w.clusters_used();
    w.close();
    REQUIRE(w.state() == fw::LogFileWriter::State::Off);
    const auto plan2 = fw::fat32_plan_log(p.card, p.fs, from, p.b.sector);
    REQUIRE(plan2);
    CHECK(plan2->number == 2);
    CHECK(plan2->first_cluster == from);

    const auto second = pattern(30'000, 28);
    const Written log = write_what_it_can(p, slow, second, *plan2);
    REQUIRE(log.writer.state() == fw::LogFileWriter::State::Done);
    CHECK(log.writer.retries() == 0);

    std::array<fw::LogFile, 4> logs{};
    REQUIRE(fw::fat32_logs(p.card, p.fs, logs, p.b.sector) == std::optional<std::size_t>{2});
    CHECK(logs[0].size == kept);
    const auto got = read_back(p.card, p.fs, logs[0], p.b);
    CHECK(std::equal(got.begin(), got.end(), first.begin()));
    CHECK(read_back(p.card, p.fs, logs[1], p.b) == second);
}
