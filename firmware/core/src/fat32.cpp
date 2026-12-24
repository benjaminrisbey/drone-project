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
// The most clusters a FAT32 volume has: entries from 0x0FFFFFF7 up mean something else.
constexpr std::uint32_t kMostClusters = 0x0FFFFFF5;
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
                                       SectorBuffer buffer, std::uint32_t& held_lba,
                                       bool& held) noexcept {
    const std::uint32_t lba = fs.fat_lba + (cluster / kEntriesPerFatSector);
    if (!held || held_lba != lba) {
        held = false;
        if (!dev.read(lba, buffer)) {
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

// A folder's entry that names a file: not deleted, not a long name's part, a folder or the label.
bool names_a_file(std::span<const std::uint8_t> entry) noexcept {
    return entry[0] != 0xE5 && entry[11] != 0x0F && (entry[11] & 0x18U) == 0;
}

LogFile log_file(std::uint32_t number, std::span<const std::uint8_t> entry) noexcept {
    return {.number = number,
            .first_cluster = (le16(entry, 20) << 16U) | le16(entry, 26),
            .size = le32(entry, 28)};
}

// Walks the top folder's entries, calling `visit(entry)` for each until it returns false or the
// folder ends. False if a sector couldn't be read, the chain is broken or the folder is too long.
template <typename Visit>
bool walk_root(SectorDevice& dev, const Fat32& fs, SectorBuffer buffer, Visit visit) noexcept {
    FolderWalk walk;
    walk.start(fs);
    for (;;) { // ended by the walk: kMostFolderSectors at most
        switch (walk.next(dev, buffer)) {
        case FolderWalk::Step::Entries:
            for (std::uint32_t e = 0; e < kEntriesPerDirSector; ++e) {
                if (!visit(buffer.subspan(static_cast<std::size_t>(e) * 32U, 32))) {
                    return true;
                }
            }
            break;
        case FolderWalk::Step::Moved:
            break;
        case FolderWalk::Step::End:
            return true;
        case FolderWalk::Step::Failed:
            return false;
        }
    }
}

} // namespace

void VolumeFinder::start() noexcept {
    fs_ = {};
    start_ = 0;
    fsinfo_ = 0;
    stage_ = Stage::First;
    state_ = State::Working;
}

bool VolumeFinder::take_boot_sector(SectorBuffer buffer) noexcept {
    if (!fat32_boot_sector(buffer)) {
        return false;
    }
    Fat32 fs;
    fs.sectors_per_cluster = buffer[13];
    const std::uint32_t reserved = le16(buffer, 14);
    fs.fat_count = buffer[16];
    const std::uint32_t total = le16(buffer, 19) != 0 ? le16(buffer, 19) : le32(buffer, 32);
    fs.fat_size = le32(buffer, 36);
    // The flags: bit 7 says the FATs aren't kept alike, and the low four which one is then in
    // use. We read the first and write them all, so only the first in use will do.
    const std::uint32_t flags = le16(buffer, 40);
    if ((flags & 0x0080U) != 0 && (flags & 0x000FU) != 0) {
        return false;
    }
    fs.root_cluster = le32(buffer, 44);
    const std::uint32_t fsinfo = le16(buffer, 48);
    fs.fat_lba = start_ + reserved;
    // In 64 bits: the sizes are the card's word for it, and two that don't fit 32 bits between
    // them must not come out as a small number that puts the data on top of the FAT.
    const std::uint64_t meta = reserved + (std::uint64_t{fs.fat_count} * fs.fat_size);
    if (total <= meta || start_ + std::uint64_t{total} > 0xFFFFFFFFULL) {
        return false;
    }
    fs.data_lba = start_ + static_cast<std::uint32_t>(meta);
    fs.clusters = (total - static_cast<std::uint32_t>(meta)) / fs.sectors_per_cluster;
    // FAT32 by the count of clusters, as the specification decides it, and no more than a FAT's
    // entries can number; a FAT big enough for them; and a top folder among them.
    if (fs.clusters < 65525 || fs.clusters > kMostClusters ||
        static_cast<std::uint64_t>(fs.fat_size) * kEntriesPerFatSector < fs.clusters + 2ULL ||
        !valid_cluster(fs, fs.root_cluster)) {
        return false;
    }
    fs_ = fs;
    fsinfo_ = fsinfo != 0 && fsinfo != 0xFFFF && fsinfo < reserved ? fsinfo : 0U;
    return true;
}

// The card's first sector: a volume's own, if the volume fills the card, or a partition table.
void VolumeFinder::first_sector(SectorBuffer buffer) noexcept {
    if (fat32_boot_sector(buffer)) {
        boot_sector(buffer);
        return;
    }
    if (buffer[510] != 0x55 || buffer[511] != 0xAA) {
        state_ = State::Failed;
        return;
    }
    // A partition table: the first partition of a FAT32 type (0x0B, or 0x0C with LBA).
    for (std::size_t i = 0; i < 4 && start_ == 0; ++i) {
        const std::size_t at = 446 + (16 * i);
        if (buffer[at + 4] == 0x0B || buffer[at + 4] == 0x0C) {
            start_ = le32(buffer, at + 8);
        }
    }
    if (start_ == 0) {
        state_ = State::Failed;
    } else {
        stage_ = Stage::Partition;
    }
}

// The volume's first sector: then FSInfo's, if it has one.
void VolumeFinder::boot_sector(SectorBuffer buffer) noexcept {
    if (!take_boot_sector(buffer)) {
        state_ = State::Failed;
    } else if (fsinfo_ != 0) {
        stage_ = Stage::FsInfo;
    } else {
        state_ = State::Done;
    }
}

VolumeFinder::State VolumeFinder::step(SectorDevice& dev, SectorBuffer buffer) noexcept {
    if (state_ != State::Working) {
        return state_;
    }
    const std::uint32_t lba =
        stage_ == Stage::First ? 0U : start_ + (stage_ == Stage::FsInfo ? fsinfo_ : 0U);
    const bool read = dev.read(lba, buffer);
    if (stage_ == Stage::FsInfo) {
        // The last, and the one a volume can do without: an FSInfo that can't be read, or isn't
        // one, is left alone.
        if (read && fsinfo_sector(buffer)) {
            fs_.fsinfo_lba = lba;
            const std::uint32_t hint = le32(buffer, 492);
            if (valid_cluster(fs_, hint)) {
                fs_.next_free_hint = hint;
            }
        }
        state_ = State::Done;
    } else if (!read) {
        state_ = State::Failed;
    } else if (stage_ == Stage::First) {
        first_sector(buffer);
    } else {
        boot_sector(buffer);
    }
    return state_;
}

std::optional<Fat32> fat32_mount(SectorDevice& dev, SectorBuffer buffer) noexcept {
    VolumeFinder finder;
    finder.start();
    while (finder.step(dev, buffer) == VolumeFinder::State::Working) {
        // three steps at most
    }
    if (finder.state() != VolumeFinder::State::Done) {
        return std::nullopt;
    }
    return finder.volume();
}

std::optional<std::size_t> fat32_logs(SectorDevice& dev, const Fat32& fs, std::span<LogFile> out,
                                      SectorBuffer buffer, std::size_t skip) noexcept {
    std::size_t count = 0;
    const bool ok = walk_root(dev, fs, buffer, [&](std::span<const std::uint8_t> e) {
        if (e[0] == 0x00) {
            return false; // the folder's end
        }
        if (!names_a_file(e)) {
            return true;
        }
        if (const auto n = log_number(e)) {
            if (count >= skip && count - skip < out.size()) {
                out[count - skip] = log_file(*n, e);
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

std::optional<LogFile> fat32_find_log(SectorDevice& dev, const Fat32& fs, std::uint32_t number,
                                      SectorBuffer buffer) noexcept {
    std::optional<LogFile> found;
    const bool ok = walk_root(dev, fs, buffer, [&](std::span<const std::uint8_t> e) {
        if (e[0] == 0x00) {
            return false; // the folder's end
        }
        if (names_a_file(e) && log_number(e) == number) {
            found = log_file(number, e);
            return false;
        }
        return true;
    });
    return ok ? found : std::nullopt;
}

void FolderWalk::start(const Fat32& fs) noexcept {
    fs_ = fs;
    cluster_ = fs.root_cluster;
    sector_ = 0;
    sectors_read_ = 0;
    lba_ = 0;
}

FolderWalk::Step FolderWalk::next(SectorDevice& dev, SectorBuffer buffer) noexcept {
    if (sector_ < fs_.sectors_per_cluster) {
        // The folder's next sector. A chain that leads back into itself never ends by itself:
        // the limit on the folder's length ends it.
        if (!valid_cluster(fs_, cluster_) || sectors_read_ >= kMostFolderSectors) {
            return Step::Failed;
        }
        lba_ = fs_.cluster_lba(cluster_) + sector_;
        if (!dev.read(lba_, buffer)) {
            return Step::Failed;
        }
        ++sector_;
        ++sectors_read_;
        return Step::Entries;
    }
    // The cluster is read: where the FAT says the folder goes on.
    std::uint32_t held_lba = 0;
    bool held = false;
    const auto next_cluster = fat_entry(dev, fs_, cluster_, buffer, held_lba, held);
    if (!next_cluster) {
        return Step::Failed;
    }
    if (*next_cluster >= kEndOfChain) {
        return Step::End;
    }
    cluster_ = *next_cluster;
    sector_ = 0;
    return Step::Moved;
}

void FileReader::open(const Fat32& fs, const LogFile& file) noexcept {
    fs_ = fs;
    file_ = file;
    cluster_index_ = 0;
    cluster_ = file.first_cluster;
    held_ = false;
    fat_held_ = false;
}

// Moves along the file's chain to its `want`th cluster, from the start again if that is behind:
// false if the chain isn't one, a FAT sector couldn't be read, or `steps`, which counts them
// for the whole of one read(), has reached the most a call may take.
bool FileReader::follow_chain(SectorDevice& dev, std::uint32_t want, SectorBuffer fat_buffer,
                              std::uint32_t& steps) noexcept {
    if (want < cluster_index_) {
        cluster_index_ = 0;
        cluster_ = file_.first_cluster;
    }
    while (cluster_index_ < want) {
        if (!valid_cluster(fs_, cluster_)) {
            return false; // before its FAT entry is looked for
        }
        if (steps++ >= kMostChainSteps) {
            return false; // far enough for one call: the next goes on from here
        }
        const auto next = fat_entry(dev, fs_, cluster_, fat_buffer, fat_held_lba_, fat_held_);
        if (!next || !valid_cluster(fs_, *next)) {
            return false;
        }
        cluster_ = *next;
        ++cluster_index_;
    }
    return valid_cluster(fs_, cluster_);
}

std::optional<std::size_t> FileReader::read(SectorDevice& dev, std::uint32_t offset,
                                            std::span<std::uint8_t> out, SectorBuffer sector,
                                            SectorBuffer fat_buffer) noexcept {
    if (offset >= file_.size) {
        return 0;
    }
    const std::size_t n = std::min<std::size_t>(out.size(), file_.size - offset);
    const std::uint32_t cluster_bytes = fs_.cluster_bytes();
    std::size_t copied = 0;
    std::uint32_t steps = 0; // along the chain, in this call
    while (copied < n) {
        const std::uint32_t pos = offset + static_cast<std::uint32_t>(copied);
        const std::uint32_t want = pos / cluster_bytes;
        // No file has more clusters than its volume: a size that says so is the card's mistake,
        // and following its chain that far would never end if the chain leads back into itself.
        if (want >= fs_.clusters) {
            return std::nullopt;
        }
        if (!follow_chain(dev, want, fat_buffer, steps)) {
            return std::nullopt;
        }
        const std::uint32_t lba = fs_.cluster_lba(cluster_) +
                                  ((pos % cluster_bytes) / static_cast<std::uint32_t>(kSector));
        if (!held_ || held_lba_ != lba) {
            held_ = false;
            if (!dev.read(lba, sector)) {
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

// ---- LogPlanner -----------------------------------------------------------------------------

void LogPlanner::start(const Fat32& fs, std::uint32_t from_cluster) noexcept {
    fs_ = fs;
    plan_ = {};
    in_folder_ = true;
    walk_.start(fs);
    highest_ = 0;
    free_found_ = false;
    first_ = valid_cluster(fs, from_cluster) ? from_cluster : 2U;
    round_ = false;
    next_ = first_;
    end_ = fs.clusters + 2U; // one past the last
    run_start_ = 0;
    run_length_ = 0;
    best_start_ = 0;
    best_length_ = 0;
    state_ = State::Working;
}

LogPlanner::State LogPlanner::step(SectorDevice& dev, SectorBuffer buffer) noexcept {
    if (state_ == State::Working) {
        if (in_folder_) {
            folder_step(dev, buffer);
        } else {
            run_step(dev, buffer);
        }
    }
    return state_;
}

// The folder's first free entry, and the log number after the highest there.
void LogPlanner::folder_step(SectorDevice& dev, SectorBuffer buffer) noexcept {
    switch (walk_.next(dev, buffer)) {
    case FolderWalk::Step::Entries:
        for (std::uint32_t index = 0; index < kEntriesPerDirSector; ++index) {
            const std::span<const std::uint8_t> e =
                buffer.subspan(static_cast<std::size_t>(index) * 32U, 32);
            const bool end = e[0] == 0x00;
            if ((end || e[0] == 0xE5) && !free_found_) {
                free_found_ = true;
                plan_.dir_lba = walk_.lba();
                plan_.dir_entry = index;
            }
            if (end) {
                folder_done();
                return;
            }
            if (names_a_file(e)) {
                if (const auto n = log_number(e)) {
                    highest_ = std::max(highest_, *n);
                }
            }
        }
        break;
    case FolderWalk::Step::Moved:
        break;
    case FolderWalk::Step::End:
        folder_done();
        break;
    case FolderWalk::Step::Failed:
        state_ = State::Failed;
        break;
    }
}

void LogPlanner::folder_done() noexcept {
    if (!free_found_ || highest_ >= kMostLogNumber) {
        state_ = State::Failed;
        return;
    }
    plan_.number = highest_ + 1U;
    in_folder_ = false;
}

bool LogPlanner::take(std::uint32_t cluster, std::uint32_t entry) noexcept {
    if (entry != 0) {
        const bool enough = run_length_ >= kLeastRunClusters;
        run_length_ = 0;
        return enough;
    }
    if (run_length_ == 0) {
        run_start_ = cluster;
    }
    ++run_length_;
    if (run_length_ > best_length_) {
        best_length_ = run_length_;
        best_start_ = run_start_;
    }
    return run_length_ >= kMostRunClusters;
}

// A run of free clusters: the first at least kLeastRunClusters long, from `first_` to the last
// cluster and then round from the first up to `first_`; or the longest seen. One sector of the
// FAT a step, and every cluster looked at once at most: so it ends, on any card, after a sector
// more than a FAT has. A card whose first free room is far from `first_` takes that long to
// plan for: stopping short instead called a card with room full, or took a scrap of it.
void LogPlanner::run_step(SectorDevice& dev, SectorBuffer buffer) noexcept {
    while (next_ >= end_) {
        // This round's clusters are all looked at. A run that is free up to the last cluster
        // will do; and after the second round, whatever was the longest.
        if (round_ || run_length_ >= kLeastRunClusters) {
            run_done();
            return;
        }
        round_ = true;
        next_ = 2U;
        end_ = first_;
        run_length_ = 0; // a run doesn't go on round from the last cluster to the first
    }
    const std::uint32_t fat_sector = next_ / kEntriesPerFatSector;
    if (!dev.read(fs_.fat_lba + fat_sector, buffer)) {
        state_ = State::Failed;
        return;
    }
    const std::uint32_t stop = std::min(end_, (fat_sector + 1U) * kEntriesPerFatSector);
    for (; next_ < stop; ++next_) {
        const std::uint32_t entry =
            le32(buffer, static_cast<std::size_t>(next_ % kEntriesPerFatSector) * 4U) &
            kClusterMask;
        if (take(next_, entry)) {
            run_done();
            return;
        }
    }
}

void LogPlanner::run_done() noexcept {
    if (best_length_ == 0) {
        state_ = State::Failed; // no cluster is free
        return;
    }
    plan_.first_cluster = best_start_;
    plan_.run_clusters = std::min(best_length_, kMostRunClusters);
    state_ = State::Done;
}

std::optional<LogPlan> fat32_plan_log(SectorDevice& dev, const Fat32& fs,
                                      std::uint32_t from_cluster, SectorBuffer buffer) noexcept {
    LogPlanner planner;
    planner.start(fs, from_cluster);
    while (planner.step(dev, buffer) == LogPlanner::State::Working) {
        // ended by the planner's own limits on what it reads
    }
    if (planner.state() != LogPlanner::State::Done) {
        return std::nullopt;
    }
    return planner.plan();
}

// ---- LogFileWriter --------------------------------------------------------------------------

LogFileWriter::LogFileWriter(std::span<std::uint8_t> ring, SectorBuffer meta) noexcept
    : ring_{ring.first(ring.size() - (ring.size() % kSector))}, meta_{meta} {}

void LogFileWriter::start_prepare(const Fat32& fs, const LogPlan& plan) noexcept {
    fs_ = fs;
    plan_ = plan;
    has_fsinfo_ = false;
    prepare_stage_ = 0;
    state_ = plan.run_clusters == 0 ? State::Off : State::Preparing;
}

// The sectors a log changes, kept as they were: the folder's, the FAT's with the run's first
// cluster and with its last, and FSInfo's if the volume has one.
void LogFileWriter::prepare_step(SectorDevice& dev) noexcept {
    if (state_ != State::Preparing) {
        return;
    }
    const auto read_into = [&](std::uint32_t lba, std::array<std::uint8_t, kSector>& copy) {
        if (!dev.read(lba, meta_)) {
            return false;
        }
        std::ranges::copy(meta_, copy.begin());
        return true;
    };
    const std::uint32_t run_last = plan_.first_cluster + plan_.run_clusters - 1U;
    bool ok = true;
    switch (prepare_stage_) {
    case 0:
        ok = read_into(plan_.dir_lba, dir_original_);
        break;
    case 1:
        ok = read_into(fs_.fat_lba + fat_sector_of(plan_.first_cluster), fat_first_original_);
        break;
    case 2:
        ok = read_into(fs_.fat_lba + fat_sector_of(run_last), fat_last_original_);
        break;
    default:
        // The last, and the one a log can do without: an FSInfo that can't be read, or isn't
        // one, is left alone.
        has_fsinfo_ = fs_.fsinfo_lba != 0 && read_into(fs_.fsinfo_lba, fsinfo_original_) &&
                      fsinfo_sector(fsinfo_original_);
        state_ = State::Ready;
        return;
    }
    if (!ok) {
        state_ = State::Off;
        return;
    }
    ++prepare_stage_;
}

bool LogFileWriter::prepare(SectorDevice& dev, const Fat32& fs, const LogPlan& plan) noexcept {
    start_prepare(fs, plan);
    while (state_ == State::Preparing) {
        prepare_step(dev); // four steps at most
    }
    return state_ == State::Ready;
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
    failed_in_a_row_ = 0;
    retries_ = 0;
    state_ = State::Logging;
}

std::uint32_t LogFileWriter::clusters_for(std::uint64_t bytes) const noexcept {
    const std::uint64_t per = fs_.cluster_bytes();
    return static_cast<std::uint32_t>((bytes + per - 1U) / per);
}

std::uint32_t LogFileWriter::clusters_used() const noexcept {
    return recorded_clusters_;
}

std::uint64_t LogFileWriter::file_room() const noexcept {
    if (state_ != State::Logging) {
        return 0;
    }
    // Files hold at most 4 GiB less a byte; a log stops well short of it.
    const std::uint64_t most = std::min<std::uint64_t>(
        static_cast<std::uint64_t>(plan_.run_clusters) * fs_.cluster_bytes(), 0xFFFF0000ULL);
    return most - std::min(head_, most);
}

std::size_t LogFileWriter::room() const noexcept {
    if (state_ != State::Logging) {
        return 0;
    }
    const std::uint64_t in_ring = head_ - tail_;
    const std::uint64_t ring_room = ring_.size() - in_ring;
    return static_cast<std::size_t>(std::min(ring_room, file_room()));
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

void LogFileWriter::close() noexcept {
    if (state_ == State::Done || state_ == State::Failed) {
        state_ = State::Off;
    }
}

void LogFileWriter::abandon() noexcept {
    if (state_ == State::Preparing || state_ == State::Ready) {
        state_ = State::Off;
    }
}

void LogFileWriter::write_failed() noexcept {
    in_flight_ = false;
    if (failed_in_a_row_ >= kMostRetries) {
        state_ = State::Failed;
        return;
    }
    ++failed_in_a_row_;
    ++retries_;
}

void LogFileWriter::start_record(bool final) noexcept {
    final_ = final;
    target_size_ = static_cast<std::uint32_t>(final ? head_ : std::min(tail_, head_));
    target_clusters_ = clusters_for(target_size_);
    if (target_clusters_ > recorded_clusters_) {
        // From the sector with the new last cluster down to the one with the last cluster
        // chained so far, whose entry changes from "last" to the next. The highest first: the
        // new clusters are marked taken, and chained to their end, before the sector that
        // joins them to the file is written. Lowest first, a power cut between two sectors
        // left the file's chain leading into clusters the FAT still called free, where the
        // next log would have been put.
        const std::uint32_t from =
            plan_.first_cluster + std::max<std::uint32_t>(recorded_clusters_, 1U) - 1U;
        fat_sector_ = fat_sector_of(plan_.first_cluster + target_clusters_ - 1U);
        fat_end_ = fat_sector_of(from);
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
        write_failed();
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
        // The bytes are still in the ring, and the record's sector is built again from what
        // it was built from: nothing has moved on, so the next poll() sends the same.
        write_failed();
        return false;
    }
    failed_in_a_row_ = 0;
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
        if (fat_sector_ > fat_end_) {
            --fat_sector_;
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
        write_failed();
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
    // Records: every kRecordEveryMs while bytes have gone since the last, and the last once all
    // the bytes are on the card. One that is due goes before more data. Data first, a card slow
    // enough to have a write's worth always waiting (16 sectors of a log come in 0.22 s) never
    // got a record at all: its folder went on saying no bytes, and a battery pulled left no file.
    const bool record_due = state_ == State::Logging && std::min(tail_, head_) > recorded_size_ &&
                            now_ms - last_record_ms_ >= kRecordEveryMs;
    if (!record_due && start_data(dev, now_ms)) {
        return;
    }
    if (state_ == State::Ending && tail_ >= head_) {
        start_record(true);
    } else if (record_due) {
        start_record(false);
    } else {
        return;
    }
    last_record_ms_ = now_ms;
    (void)start_meta(dev);
}

} // namespace fw
