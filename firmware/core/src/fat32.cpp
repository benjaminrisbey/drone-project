#include "fw/fat32.hpp"

#include <algorithm>

namespace fw {

namespace {

constexpr std::uint32_t kEntriesPerFatSector = kSector / 4;
constexpr std::uint32_t kEntriesPerDirSector = kSector / 32;
constexpr std::uint32_t kEndOfChain = 0x0FFFFFF8;  // and up: a file's last cluster
constexpr std::uint32_t kLastCluster = 0x0FFFFFFF; // what we write for one
constexpr std::uint32_t kClusterMask = 0x0FFFFFFF; // the top four bits are reserved
constexpr std::uint32_t kUnknown = 0xFFFFFFFF;     // FSInfo: not known
// The most FAT sectors a plan reads looking for free clusters: 128 Ki clusters.
constexpr std::uint32_t kMostFatSectorsScanned = 1024;
// No date: 1 January 1980, FAT's first day (day 1, month 1, year 0).
constexpr std::uint16_t kNoDate = 0x0021;

std::uint32_t le16(std::span<const std::uint8_t> b, std::size_t at) noexcept {
    return static_cast<std::uint32_t>(b[at]) | (static_cast<std::uint32_t>(b[at + 1]) << 8U);
}

std::uint32_t le32(std::span<const std::uint8_t> b, std::size_t at) noexcept {
    return le16(b, at) | (le16(b, at + 2) << 16U);
}

void put16(std::span<std::uint8_t> b, std::size_t at, std::uint32_t v) noexcept {
    b[at] = static_cast<std::uint8_t>(v & 0xFFU);
    b[at + 1] = static_cast<std::uint8_t>((v >> 8U) & 0xFFU);
}

void put32(std::span<std::uint8_t> b, std::size_t at, std::uint32_t v) noexcept {
    put16(b, at, v & 0xFFFFU);
    put16(b, at + 2, v >> 16U);
}

// A FAT32 volume's first sector, by the fields FAT32 must have: 512-byte sectors, a power of
// two of them a cluster, a FAT of 32-bit entries (the 16-bit sizes 0), and the signature.
bool fat32_boot_sector(std::span<const std::uint8_t> b) noexcept {
    const std::uint32_t spc = b[13];
    return (b[0] == 0xEB || b[0] == 0xE9) && b[510] == 0x55 && b[511] == 0xAA &&
           le16(b, 11) == kSector && spc != 0 && (spc & (spc - 1U)) == 0 && le16(b, 14) != 0 &&
           (b[16] == 1 || b[16] == 2) && le16(b, 17) == 0 && le16(b, 22) == 0 && le32(b, 36) != 0;
}

bool fsinfo_sector(std::span<const std::uint8_t> b) noexcept {
    return le32(b, 0) == 0x41615252U && le32(b, 484) == 0x61417272U && le32(b, 508) == 0xAA550000U;
}

// Reads the FAT entry of `cluster`, reading its sector into `buffer` unless that already holds
// it (`held_lba`, valid if `held`).
std::optional<std::uint32_t> fat_entry(SectorDevice& dev, const Fat32& fs, std::uint32_t cluster,
                                       std::span<std::uint8_t> buffer, std::uint32_t& held_lba,
                                       bool& held) noexcept {
    const std::uint32_t lba = fs.fat_lba + (cluster / kEntriesPerFatSector);
    if (!held || held_lba != lba) {
        held = false;
        if (!dev.read(lba, buffer.first(kSector))) {
            return std::nullopt;
        }
        held_lba = lba;
        held = true;
    }
    return le32(buffer, static_cast<std::size_t>(cluster % kEntriesPerFatSector) * 4U) &
           kClusterMask;
}

bool valid_cluster(const Fat32& fs, std::uint32_t cluster) noexcept {
    return cluster >= 2 && cluster <= fs.clusters + 1U;
}

// LOGnnnnn.BFL: its number, else nothing.
std::optional<std::uint32_t> log_number(std::span<const std::uint8_t> entry) noexcept {
    if (entry[0] != 'L' || entry[1] != 'O' || entry[2] != 'G' || entry[8] != 'B' ||
        entry[9] != 'F' || entry[10] != 'L') {
        return std::nullopt;
    }
    std::uint32_t n = 0;
    for (std::size_t i = 3; i < 8; ++i) {
        if (entry[i] < '0' || entry[i] > '9') {
            return std::nullopt;
        }
        n = (n * 10U) + static_cast<std::uint32_t>(entry[i] - '0');
    }
    return n;
}

// Walks the top folder's entries, calling `visit(lba, index, entry)` for each until it returns
// false or the folder ends. False if a sector couldn't be read or the chain is broken.
template <typename Visit>
bool walk_root(SectorDevice& dev, const Fat32& fs, std::span<std::uint8_t> buffer,
               Visit visit) noexcept {
    std::uint32_t cluster = fs.root_cluster;
    for (std::uint32_t hops = 0; hops <= fs.clusters; ++hops) {
        if (!valid_cluster(fs, cluster)) {
            return false;
        }
        for (std::uint32_t s = 0; s < fs.sectors_per_cluster; ++s) {
            const std::uint32_t lba = fs.cluster_lba(cluster) + s;
            if (!dev.read(lba, buffer.first(kSector))) {
                return false;
            }
            for (std::uint32_t e = 0; e < kEntriesPerDirSector; ++e) {
                const auto entry = buffer.subspan(static_cast<std::size_t>(e) * 32U, 32);
                if (!visit(lba, e, entry)) {
                    return true;
                }
            }
        }
        std::uint32_t held_lba = 0;
        bool held = false;
        const auto next = fat_entry(dev, fs, cluster, buffer, held_lba, held);
        if (!next) {
            return false;
        }
        if (*next >= kEndOfChain) {
            return true;
        }
        cluster = *next;
    }
    return false; // a loop
}

} // namespace

std::optional<Fat32> fat32_mount(SectorDevice& dev, std::span<std::uint8_t> buffer) noexcept {
    const auto b = buffer.first(kSector);
    if (!dev.read(0, b)) {
        return std::nullopt;
    }
    std::uint32_t start = 0;
    if (!fat32_boot_sector(b)) {
        if (b[510] != 0x55 || b[511] != 0xAA) {
            return std::nullopt;
        }
        // A partition table: the first partition of a FAT32 type (0x0B, or 0x0C with LBA).
        for (std::size_t i = 0; i < 4 && start == 0; ++i) {
            const std::size_t at = 446 + (16 * i);
            if (b[at + 4] == 0x0B || b[at + 4] == 0x0C) {
                start = le32(b, at + 8);
            }
        }
        if (start == 0 || !dev.read(start, b) || !fat32_boot_sector(b)) {
            return std::nullopt;
        }
    }
    Fat32 fs;
    fs.sectors_per_cluster = b[13];
    const std::uint32_t reserved = le16(b, 14);
    fs.fat_count = b[16];
    const std::uint32_t total = le16(b, 19) != 0 ? le16(b, 19) : le32(b, 32);
    fs.fat_size = le32(b, 36);
    fs.root_cluster = le32(b, 44);
    const std::uint32_t fsinfo = le16(b, 48);
    fs.fat_lba = start + reserved;
    const std::uint32_t meta = reserved + (fs.fat_count * fs.fat_size);
    if (total <= meta) {
        return std::nullopt;
    }
    fs.data_lba = start + meta;
    fs.clusters = (total - meta) / fs.sectors_per_cluster;
    // FAT32 by the count of clusters, as the specification decides it; a FAT big enough for
    // them; and a top folder among them.
    if (fs.clusters < 65525 ||
        static_cast<std::uint64_t>(fs.fat_size) * kEntriesPerFatSector < fs.clusters + 2ULL ||
        !valid_cluster(fs, fs.root_cluster)) {
        return std::nullopt;
    }
    if (fsinfo != 0 && fsinfo != 0xFFFF && fsinfo < reserved && dev.read(start + fsinfo, b) &&
        fsinfo_sector(b)) {
        fs.fsinfo_lba = start + fsinfo;
        const std::uint32_t hint = le32(b, 492);
        if (valid_cluster(fs, hint)) {
            fs.next_free_hint = hint;
        }
    }
    return fs;
}

std::optional<std::size_t> fat32_logs(SectorDevice& dev, const Fat32& fs, std::span<LogFile> out,
                                      std::span<std::uint8_t> buffer, std::size_t skip) noexcept {
    std::size_t count = 0;
    const bool ok = walk_root(
        dev, fs, buffer, [&](std::uint32_t, std::uint32_t, std::span<const std::uint8_t> e) {
            if (e[0] == 0x00) {
                return false; // the folder's end
            }
            // Not deleted, not a long name's part, a folder or the label.
            if (e[0] == 0xE5 || (e[11] & 0x18U) != 0 || e[11] == 0x0F) {
                return true;
            }
            if (const auto n = log_number(e)) {
                if (count >= skip && count - skip < out.size()) {
                    out[count - skip] = {.number = *n,
                                         .first_cluster = (le16(e, 20) << 16U) | le16(e, 26),
                                         .size = le32(e, 28)};
                }
                ++count;
            }
            return true;
        });
    if (!ok) {
        return std::nullopt;
    }
    return count;
}

void FileReader::open(const Fat32& fs, const LogFile& file) noexcept {
    fs_ = fs;
    file_ = file;
    cluster_index_ = 0;
    cluster_ = file.first_cluster;
    held_ = false;
    fat_held_ = false;
}

std::optional<std::size_t> FileReader::read(SectorDevice& dev, std::uint32_t offset,
                                            std::span<std::uint8_t> out,
                                            std::span<std::uint8_t> sector,
                                            std::span<std::uint8_t> fat_buffer) noexcept {
    if (offset >= file_.size) {
        return 0;
    }
    const std::size_t n = std::min<std::size_t>(out.size(), file_.size - offset);
    const std::uint32_t cluster_bytes = fs_.cluster_bytes();
    std::size_t copied = 0;
    while (copied < n) {
        const std::uint32_t pos = offset + static_cast<std::uint32_t>(copied);
        const std::uint32_t want = pos / cluster_bytes;
        if (want < cluster_index_) {
            cluster_index_ = 0;
            cluster_ = file_.first_cluster;
        }
        while (cluster_index_ < want) {
            const auto next = fat_entry(dev, fs_, cluster_, fat_buffer, fat_held_lba_, fat_held_);
            if (!next || !valid_cluster(fs_, *next)) {
                return std::nullopt;
            }
            cluster_ = *next;
            ++cluster_index_;
        }
        if (!valid_cluster(fs_, cluster_)) {
            return std::nullopt;
        }
        const std::uint32_t lba = fs_.cluster_lba(cluster_) +
                                  ((pos % cluster_bytes) / static_cast<std::uint32_t>(kSector));
        if (!held_ || held_lba_ != lba) {
            held_ = false;
            if (!dev.read(lba, sector.first(kSector))) {
                return std::nullopt;
            }
            held_lba_ = lba;
            held_ = true;
        }
        const std::size_t within = pos % kSector;
        const std::size_t take = std::min(kSector - within, n - copied);
        std::copy_n(sector.begin() + static_cast<std::ptrdiff_t>(within), take,
                    out.begin() + static_cast<std::ptrdiff_t>(copied));
        copied += take;
    }
    return copied;
}

namespace {

// The longest run of free clusters seen, and the one being counted.
struct RunSearch {
    std::uint32_t start{};
    std::uint32_t length{};
    std::uint32_t best_start{};
    std::uint32_t best{};

    // Takes the next cluster's FAT entry. True once a run long enough has ended, or one as long
    // as wanted has been found.
    bool take(std::uint32_t cluster, std::uint32_t entry) noexcept {
        if (entry != 0) {
            const bool enough = length >= kLeastRunClusters;
            length = 0;
            return enough;
        }
        if (length == 0) {
            start = cluster;
        }
        ++length;
        if (length > best) {
            best = length;
            best_start = start;
        }
        return length >= kMostRunClusters;
    }
};

struct Run {
    std::uint32_t first{};
    std::uint32_t length{};
};

std::optional<Run> best_run(const RunSearch& search) noexcept {
    if (search.best == 0) {
        return std::nullopt;
    }
    return Run{.first = search.best_start, .length = std::min(search.best, kMostRunClusters)};
}

// A run of free clusters: the first at least kLeastRunClusters long, from `from` to the last
// cluster and then round from the first up to `from`; or the longest seen.
std::optional<Run> find_free_run(SectorDevice& dev, const Fat32& fs, std::uint32_t from,
                                 std::span<std::uint8_t> buffer) noexcept {
    const std::uint32_t first = valid_cluster(fs, from) ? from : 2U;
    RunSearch search;
    std::uint32_t held_lba = 0;
    bool held = false;
    std::uint32_t sectors_read = 0;
    for (const bool round : {false, true}) {
        const std::uint32_t begin = round ? 2U : first;
        const std::uint32_t end = round ? first : fs.clusters + 2U; // one past
        search.length = 0; // a run doesn't go on round from the last cluster to the first
        for (std::uint32_t c = begin; c < end; ++c) {
            const bool was_held = held;
            const std::uint32_t lba_before = held_lba;
            const auto entry = fat_entry(dev, fs, c, buffer, held_lba, held);
            if (!entry) {
                return std::nullopt;
            }
            if (!was_held || held_lba != lba_before) {
                ++sectors_read;
            }
            if (search.take(c, *entry) || sectors_read >= kMostFatSectorsScanned) {
                return best_run(search);
            }
        }
        if (search.length >= kLeastRunClusters) {
            return best_run(search); // free up to the last cluster
        }
    }
    return best_run(search);
}

// The folder's first free entry, and the log number after the highest there.
std::optional<LogPlan> find_log_entry(SectorDevice& dev, const Fat32& fs,
                                      std::span<std::uint8_t> buffer) noexcept {
    LogPlan plan;
    std::uint32_t highest = 0;
    bool free_found = false;
    const bool ok =
        walk_root(dev, fs, buffer,
                  [&](std::uint32_t lba, std::uint32_t index, std::span<const std::uint8_t> e) {
                      const bool end = e[0] == 0x00;
                      if ((end || e[0] == 0xE5) && !free_found) {
                          free_found = true;
                          plan.dir_lba = lba;
                          plan.dir_entry = index;
                      }
                      if (end) {
                          return false;
                      }
                      if (e[0] != 0xE5 && e[11] != 0x0F && (e[11] & 0x18U) == 0) {
                          if (const auto n = log_number(e)) {
                              highest = std::max(highest, *n);
                          }
                      }
                      return true;
                  });
    if (!ok || !free_found || highest >= kMostLogNumber) {
        return std::nullopt;
    }
    plan.number = highest + 1U;
    return plan;
}

} // namespace

std::optional<LogPlan> fat32_plan_log(SectorDevice& dev, const Fat32& fs,
                                      std::uint32_t from_cluster,
                                      std::span<std::uint8_t> buffer) noexcept {
    std::optional<LogPlan> plan = find_log_entry(dev, fs, buffer);
    if (!plan) {
        return std::nullopt;
    }
    const std::optional<Run> run = find_free_run(dev, fs, from_cluster, buffer);
    if (!run) {
        return std::nullopt;
    }
    plan->first_cluster = run->first;
    plan->run_clusters = run->length;
    return plan;
}

// ---- LogFileWriter --------------------------------------------------------------------------

LogFileWriter::LogFileWriter(std::span<std::uint8_t> ring, std::span<std::uint8_t> meta) noexcept
    : ring_{ring.first(ring.size() - (ring.size() % kSector))}, meta_{meta.first(kSector)} {}

bool LogFileWriter::prepare(SectorDevice& dev, const Fat32& fs, const LogPlan& plan) noexcept {
    state_ = State::Off;
    fs_ = fs;
    plan_ = plan;
    const auto read_into = [&](std::uint32_t lba, std::array<std::uint8_t, kSector>& copy) {
        if (!dev.read(lba, meta_)) {
            return false;
        }
        std::ranges::copy(meta_, copy.begin());
        return true;
    };
    const std::uint32_t run_last = plan.first_cluster + plan.run_clusters - 1U;
    if (plan.run_clusters == 0 || !read_into(plan.dir_lba, dir_original_) ||
        !read_into(fs.fat_lba + fat_sector_of(plan.first_cluster), fat_first_original_) ||
        !read_into(fs.fat_lba + fat_sector_of(run_last), fat_last_original_)) {
        return false;
    }
    has_fsinfo_ = fs.fsinfo_lba != 0 && read_into(fs.fsinfo_lba, fsinfo_original_) &&
                  fsinfo_sector(fsinfo_original_);
    state_ = State::Ready;
    return true;
}

void LogFileWriter::begin(std::uint32_t now_ms) noexcept {
    if (state_ != State::Ready) {
        return;
    }
    head_ = 0;
    tail_ = 0;
    padded_ = false;
    recorded_size_ = 0;
    recorded_clusters_ = 0;
    last_record_ms_ = now_ms;
    last_data_ms_ = now_ms;
    stage_ = Stage::None;
    in_flight_ = false;
    fsinfo_marked_ = false;
    state_ = State::Logging;
}

std::uint32_t LogFileWriter::clusters_for(std::uint64_t bytes) const noexcept {
    const std::uint64_t per = fs_.cluster_bytes();
    return static_cast<std::uint32_t>((bytes + per - 1U) / per);
}

std::uint32_t LogFileWriter::clusters_used() const noexcept {
    return recorded_clusters_;
}

std::size_t LogFileWriter::room() const noexcept {
    if (state_ != State::Logging) {
        return 0;
    }
    const std::uint64_t in_ring = head_ - tail_;
    const std::uint64_t ring_room = ring_.size() - in_ring;
    const std::uint64_t run_bytes =
        static_cast<std::uint64_t>(plan_.run_clusters) * fs_.cluster_bytes();
    // Files hold at most 4 GiB less a byte; a log stops well short of it.
    const std::uint64_t file_room =
        std::min<std::uint64_t>(run_bytes, 0xFFFF0000ULL) - std::min(head_, run_bytes);
    return static_cast<std::size_t>(std::min(ring_room, file_room));
}

void LogFileWriter::append(std::span<const std::uint8_t> bytes) noexcept {
    const std::size_t n = std::min(bytes.size(), room());
    for (std::size_t i = 0; i < n;) {
        const auto at = static_cast<std::size_t>((head_ + i) % ring_.size());
        const std::size_t take = std::min(n - i, ring_.size() - at);
        std::copy_n(bytes.begin() + static_cast<std::ptrdiff_t>(i), take,
                    ring_.begin() + static_cast<std::ptrdiff_t>(at));
        i += take;
    }
    head_ += n;
}

void LogFileWriter::end() noexcept {
    if (state_ == State::Logging) {
        state_ = State::Ending;
    } else if (state_ == State::Ready) {
        state_ = State::Off; // never begun: nothing on the card to finish
    }
}

void LogFileWriter::start_record(bool final) noexcept {
    final_ = final;
    target_size_ = static_cast<std::uint32_t>(final ? head_ : std::min(tail_, head_));
    target_clusters_ = clusters_for(target_size_);
    if (target_clusters_ > recorded_clusters_) {
        // From the sector with the last cluster chained so far, whose entry changes from "last"
        // to the next, to the sector with the new last.
        const std::uint32_t from =
            plan_.first_cluster + std::max<std::uint32_t>(recorded_clusters_, 1U) - 1U;
        fat_sector_ = fat_sector_of(from);
        fat_end_ = fat_sector_of(plan_.first_cluster + target_clusters_ - 1U);
        fat_copy_ = 0;
        stage_ = Stage::Fat;
    } else {
        stage_ = Stage::Dir;
    }
}

void LogFileWriter::build_fat(std::uint32_t fat_sector) noexcept {
    const std::uint32_t run_last = plan_.first_cluster + plan_.run_clusters - 1U;
    if (fat_sector == fat_sector_of(plan_.first_cluster)) {
        std::ranges::copy(fat_first_original_, meta_.begin());
    } else if (fat_sector == fat_sector_of(run_last)) {
        std::ranges::copy(fat_last_original_, meta_.begin());
    } else {
        std::ranges::fill(meta_, std::uint8_t{0}); // inside the run: all free
    }
    const std::uint32_t last = plan_.first_cluster + target_clusters_ - 1U;
    const std::uint32_t first_here =
        std::max(plan_.first_cluster, fat_sector * kEntriesPerFatSector);
    const std::uint32_t last_here = std::min(last, ((fat_sector + 1U) * kEntriesPerFatSector) - 1U);
    for (std::uint32_t c = first_here; c <= last_here; ++c) {
        const std::size_t at = static_cast<std::size_t>(c % kEntriesPerFatSector) * 4U;
        const std::uint32_t reserved = le32(meta_, at) & ~kClusterMask;
        put32(meta_, at, reserved | (c == last ? kLastCluster : c + 1U));
    }
}

void LogFileWriter::build_dir() noexcept {
    std::ranges::copy(dir_original_, meta_.begin());
    const auto e = meta_.subspan(static_cast<std::size_t>(plan_.dir_entry) * 32U, 32);
    std::ranges::fill(e, std::uint8_t{0});
    e[0] = 'L';
    e[1] = 'O';
    e[2] = 'G';
    std::uint32_t n = plan_.number;
    for (std::size_t i = 7; i >= 3; --i) {
        e[i] = static_cast<std::uint8_t>('0' + (n % 10U));
        n /= 10U;
    }
    e[8] = 'B';
    e[9] = 'F';
    e[10] = 'L';
    e[11] = 0x20;          // an archive: a plain file
    put16(e, 16, kNoDate); // created
    put16(e, 18, kNoDate); // last opened
    put16(e, 24, kNoDate); // last written
    const std::uint32_t first = target_clusters_ > 0 ? plan_.first_cluster : 0U;
    put16(e, 20, first >> 16U);
    put16(e, 26, first & 0xFFFFU);
    put32(e, 28, target_size_);
}

void LogFileWriter::build_fsinfo() noexcept {
    std::ranges::copy(fsinfo_original_, meta_.begin());
    const std::uint32_t free = le32(fsinfo_original_, 488);
    if (final_) {
        // As it was, less the log's clusters, if it was known; and the first free cluster after
        // the log as the next place to look.
        put32(meta_, 488,
              free == kUnknown || free < target_clusters_ ? kUnknown : free - target_clusters_);
        put32(meta_, 492, plan_.first_cluster + target_clusters_);
    } else {
        put32(meta_, 488, kUnknown); // while the log grows, the count isn't kept up
    }
}

bool LogFileWriter::start_meta(AsyncSectorDevice& dev) noexcept {
    std::uint32_t lba = 0;
    switch (stage_) {
    case Stage::Fat:
        build_fat(fat_sector_);
        lba = fs_.fat_lba + (fat_copy_ * fs_.fat_size) + fat_sector_;
        break;
    case Stage::Dir:
        build_dir();
        lba = plan_.dir_lba;
        break;
    case Stage::FsInfo:
        build_fsinfo();
        lba = fs_.fsinfo_lba;
        break;
    case Stage::None:
        return true;
    }
    if (!dev.start_write(lba, meta_)) {
        state_ = State::Failed;
        return false;
    }
    in_flight_ = true;
    in_flight_data_ = false;
    return true;
}

bool LogFileWriter::finish_write(AsyncSectorDevice& dev) noexcept {
    const AsyncSectorDevice::State st = dev.poll();
    if (st == AsyncSectorDevice::State::Busy) {
        return false;
    }
    in_flight_ = false;
    if (st == AsyncSectorDevice::State::Failed) {
        state_ = State::Failed;
        return false;
    }
    if (in_flight_data_) {
        tail_ += in_flight_sectors_ * kSector;
    } else {
        next_stage();
    }
    return true;
}

void LogFileWriter::next_stage() noexcept {
    switch (stage_) {
    case Stage::Fat:
        if (++fat_copy_ < fs_.fat_count) {
            break;
        }
        fat_copy_ = 0;
        if (fat_sector_ < fat_end_) {
            ++fat_sector_;
            break;
        }
        recorded_clusters_ = target_clusters_;
        stage_ = Stage::Dir;
        break;
    case Stage::Dir:
        recorded_size_ = target_size_;
        // FSInfo's free count is marked unknown at the first record, and set at the last.
        stage_ = has_fsinfo_ && (final_ || !fsinfo_marked_) ? Stage::FsInfo : Stage::None;
        break;
    case Stage::FsInfo:
        fsinfo_marked_ = true;
        stage_ = Stage::None;
        break;
    case Stage::None:
        break;
    }
    if (stage_ == Stage::None && final_) {
        state_ = State::Done;
    }
}

bool LogFileWriter::start_data(AsyncSectorDevice& dev, std::uint32_t now_ms) noexcept {
    // A whole number of sectors, at least kLeastChunk of them unless ending or they have waited;
    // at the end, the last part sector with its spare bytes zeroed.
    const bool ending = state_ == State::Ending;
    const std::uint64_t waiting = head_ > tail_ ? head_ - tail_ : 0;
    if (ending && waiting % kSector != 0 && !padded_) {
        const auto at = static_cast<std::size_t>(head_ % ring_.size());
        const std::size_t to = ((at / kSector) + 1U) * kSector;
        std::ranges::fill(ring_.subspan(at, to - at), std::uint8_t{0});
        padded_ = true;
    }
    const std::uint64_t sectors = ending ? (waiting + kSector - 1U) / kSector : waiting / kSector;
    const bool waited = now_ms - last_data_ms_ >= kMostWaitMs;
    if (sectors < kLeastChunk && (sectors == 0 || (!ending && !waited))) {
        return false;
    }
    const std::size_t ring_sectors = ring_.size() / kSector;
    const auto first = static_cast<std::size_t>((tail_ / kSector) % ring_sectors);
    const std::size_t n =
        std::min({static_cast<std::size_t>(sectors), ring_sectors - first, kMostChunk});
    const auto lba =
        static_cast<std::uint32_t>(fs_.cluster_lba(plan_.first_cluster) + (tail_ / kSector));
    if (!dev.start_write(lba, ring_.subspan(first * kSector, n * kSector))) {
        state_ = State::Failed;
        return true;
    }
    in_flight_ = true;
    in_flight_data_ = true;
    in_flight_sectors_ = n;
    last_data_ms_ = now_ms;
    return true;
}

void LogFileWriter::poll(AsyncSectorDevice& dev, std::uint32_t now_ms) noexcept {
    if (state_ != State::Logging && state_ != State::Ending) {
        return;
    }
    if (in_flight_ && !finish_write(dev)) {
        return;
    }
    if (state_ == State::Done) {
        return;
    }
    if (stage_ != Stage::None) {
        (void)start_meta(dev);
        return;
    }
    if (start_data(dev, now_ms)) {
        return;
    }
    // Records: every kRecordEveryMs while bytes have gone since the last, and the last once all
    // the bytes are on the card.
    if (state_ == State::Ending && tail_ >= head_) {
        start_record(true);
    } else if (std::min(tail_, head_) > recorded_size_ &&
               now_ms - last_record_ms_ >= kRecordEveryMs) {
        start_record(false);
    } else {
        return;
    }
    last_record_ms_ = now_ms;
    (void)start_meta(dev);
}

} // namespace fw
