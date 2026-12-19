// The microSD card's FAT32 file system, as much of it as the flight log needs: finding the
// volume, listing the logs in its top folder and reading them back, and writing a new one.
//
// FAT32, briefly (Microsoft's "FAT32 File System Specification"): the volume's first sector
// says where everything is. The data area is cut into clusters of a few sectors, numbered from 2.
// The FAT, kept twice, has a 32-bit entry for each cluster: 0 if free, else the next cluster of
// its file, or 0x0FFFFFF8 and up for a file's last. A folder is a file of 32-byte entries, each
// a name in 8.3 form, a first cluster and a size. The top folder starts at the cluster the
// first sector names.
//
// A log is written as a file whose clusters follow one another, into a run of free clusters
// found while disarmed: so where its data goes needs no reading while it flies. LogFileWriter
// writes it in the background, a run of sectors at a time, and every second brings the FAT and
// the folder up to what has been written, data first: so a power cut leaves a file a second or
// so short, never one that claims more than is there.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace fw {

inline constexpr std::size_t kSector = 512;

// Reads and writes whole sectors, waiting: the card while disarmed, or a file in the tests.
class SectorDevice {
public:
    SectorDevice(const SectorDevice&) = delete;
    SectorDevice& operator=(const SectorDevice&) = delete;
    SectorDevice(SectorDevice&&) = delete;
    SectorDevice& operator=(SectorDevice&&) = delete;

    virtual bool read(std::uint32_t lba, std::span<std::uint8_t> out) = 0;
    virtual bool write(std::uint32_t lba, std::span<const std::uint8_t> data) = 0;

protected:
    SectorDevice() = default;
    ~SectorDevice() = default;
};

// Writes whole sectors in the background: the card while flying.
class AsyncSectorDevice {
public:
    enum class State : std::uint8_t { Idle, Busy, Failed };

    AsyncSectorDevice(const AsyncSectorDevice&) = delete;
    AsyncSectorDevice& operator=(const AsyncSectorDevice&) = delete;
    AsyncSectorDevice(AsyncSectorDevice&&) = delete;
    AsyncSectorDevice& operator=(AsyncSectorDevice&&) = delete;

    // Starts writing `data`, which must stay as it is until poll() says Idle again.
    virtual bool start_write(std::uint32_t lba, std::span<const std::uint8_t> data) = 0;
    virtual State poll() = 0;

protected:
    AsyncSectorDevice() = default;
    ~AsyncSectorDevice() = default;
};

// Where a FAT32 volume keeps things.
struct Fat32 {
    std::uint32_t fat_lba{};  // the first FAT's first sector
    std::uint32_t fat_size{}; // sectors in each FAT
    std::uint8_t fat_count{};
    std::uint8_t sectors_per_cluster{};
    std::uint32_t data_lba{}; // cluster 2's first sector
    std::uint32_t clusters{}; // data clusters, numbered 2 .. clusters + 1
    std::uint32_t root_cluster{};
    std::uint32_t fsinfo_lba{};      // 0: none
    std::uint32_t next_free_hint{2}; // FSInfo's guess at the first free cluster

    [[nodiscard]] std::uint32_t cluster_lba(std::uint32_t cluster) const noexcept {
        return data_lba + ((cluster - 2U) * sectors_per_cluster);
    }
    [[nodiscard]] std::uint32_t cluster_bytes() const noexcept {
        return sectors_per_cluster * static_cast<std::uint32_t>(kSector);
    }
};

// Finds the FAT32 volume: one filling the card, or the first partition of the card's partition
// table. `buffer` is a sector of scratch. Nothing if there is none, or it isn't FAT32 with
// 512-byte sectors.
std::optional<Fat32> fat32_mount(SectorDevice& dev, std::span<std::uint8_t> buffer) noexcept;

// A log in the top folder, named as Betaflight names its: LOG00001.BFL and up.
struct LogFile {
    std::uint32_t number{};
    std::uint32_t first_cluster{};
    std::uint32_t size{};
};

inline constexpr std::uint32_t kMostLogNumber = 99'999;

// The logs in the top folder, in the folder's order: from the `skip`th, as many as fit in `out`.
// Returns how many there are in all, or nothing if the folder couldn't be read.
std::optional<std::size_t> fat32_logs(SectorDevice& dev, const Fat32& fs, std::span<LogFile> out,
                                      std::span<std::uint8_t> buffer,
                                      std::size_t skip = 0) noexcept;

// Reads one file, keeping its place in the cluster chain, so that reading straight through
// costs one FAT read for each cluster. Its buffers are a sector each.
class FileReader {
public:
    void open(const Fat32& fs, const LogFile& file) noexcept;

    // Copies the file's bytes from `offset` into `out`, as many as there are up to its size:
    // returns how many (0 from its end on), or nothing on an error. `sector` is where they are
    // read to, and the reader remembers which sector it holds, so asking for the next bytes in the
    // same sector reads nothing.
    std::optional<std::size_t> read(SectorDevice& dev, std::uint32_t offset,
                                    std::span<std::uint8_t> out, std::span<std::uint8_t> sector,
                                    std::span<std::uint8_t> fat_buffer) noexcept;

private:
    Fat32 fs_{};
    LogFile file_{};
    std::uint32_t cluster_index_{}; // where in the chain `cluster_` is
    std::uint32_t cluster_{};
    std::uint32_t held_lba_{}; // the sector `sector` holds, if `held_`
    bool held_{};
    std::uint32_t fat_held_lba_{}; // and the FAT sector `fat_buffer` holds
    bool fat_held_{};
};

// Where the next log goes: its number, a free entry in the top folder, and a run of free
// clusters in a row.
struct LogPlan {
    std::uint32_t number{};
    std::uint32_t dir_lba{};       // the folder's sector with the free entry
    std::uint32_t dir_entry{};     // which of its 16 entries
    std::uint32_t first_cluster{}; // the run's start
    std::uint32_t run_clusters{};  // and its length, at most kMostRunClusters
};

// The longest run looked for: 256 MiB with 32 KiB clusters, an hour and a half of log. The FAT
// is read up to the end of it, a sector for every 128 clusters.
inline constexpr std::uint32_t kMostRunClusters = 8192;
// A run is taken only if it is at least this long, or the longest there is.
inline constexpr std::uint32_t kLeastRunClusters = 256;

// Plans the next log, looking for free clusters from `from_cluster` on. Nothing if the folder is
// full (Betaflight's logs, and ours, go only in the top folder), the numbers have run out, or no
// cluster is free.
std::optional<LogPlan> fat32_plan_log(SectorDevice& dev, const Fat32& fs,
                                      std::uint32_t from_cluster,
                                      std::span<std::uint8_t> buffer) noexcept;

// Writes one log in the background (see the top of this file).
class LogFileWriter {
public:
    enum class State : std::uint8_t {
        Off,     // no log: prepare() to get one ready
        Ready,   // prepared: begin() starts it
        Logging, // taking bytes
        Ending,  // end() was called: writing what is left, then the FAT, the folder and FSInfo
        Done,    // the log is whole on the card: prepare() the next
        Failed,  // the card failed: nothing more is written
    };

    // `ring` takes the log's bytes before they go to the card, and `meta` is a sector for the
    // FAT's, the folder's and FSInfo's sectors as they are written: both where the card's DMA
    // reaches. `ring` is a whole number of sectors.
    LogFileWriter(std::span<std::uint8_t> ring, std::span<std::uint8_t> meta) noexcept;

    // Gets a log ready while disarmed, waiting for the card: reads the sectors it will change.
    bool prepare(SectorDevice& dev, const Fat32& fs, const LogPlan& plan) noexcept;
    void begin(std::uint32_t now_ms) noexcept;

    // How many more bytes append() takes now: what the ring has room for, and no more than the
    // run of clusters holds.
    [[nodiscard]] std::size_t room() const noexcept;
    // Takes bytes for the log, at most room().
    void append(std::span<const std::uint8_t> bytes) noexcept;
    // No more bytes: write the rest, and close the file.
    void end() noexcept;

    // Moves the writing on: call it often. Nothing in it waits.
    void poll(AsyncSectorDevice& dev, std::uint32_t now_ms) noexcept;

    [[nodiscard]] State state() const noexcept {
        return state_;
    }
    // The bytes taken, and those the folder says the file has.
    [[nodiscard]] std::uint32_t taken() const noexcept {
        return static_cast<std::uint32_t>(head_);
    }
    [[nodiscard]] std::uint32_t recorded() const noexcept {
        return recorded_size_;
    }
    [[nodiscard]] const LogPlan& plan() const noexcept {
        return plan_;
    }
    // Clusters the log took: where the next log's run starts.
    [[nodiscard]] std::uint32_t clusters_used() const noexcept;

    // Sectors in a write of the log's bytes: at least kLeastChunk unless ending or the bytes
    // have waited kMostWaitMs, and at most kMostChunk.
    static constexpr std::size_t kLeastChunk = 16;
    static constexpr std::size_t kMostChunk = 64;
    static constexpr std::uint32_t kMostWaitMs = 500;
    // How often the FAT and the folder are brought up to date.
    static constexpr std::uint32_t kRecordEveryMs = 1000;

private:
    // A record: the FAT's sectors from the one with the last cluster recorded to the one with the
    // new last (each copy of the FAT), then the folder's sector, then FSInfo's. One write at a
    // time, data first; the next is chosen as the last is done.
    enum class Stage : std::uint8_t { None, Fat, Dir, FsInfo };

    void start_record(bool final) noexcept;
    bool start_meta(AsyncSectorDevice& dev) noexcept;
    // Sees whether the write in flight is done: true if so (and the next may start).
    bool finish_write(AsyncSectorDevice& dev) noexcept;
    void next_stage() noexcept;
    // Starts writing the log's bytes, if enough are waiting: true if it started one.
    bool start_data(AsyncSectorDevice& dev, std::uint32_t now_ms) noexcept;
    void build_fat(std::uint32_t fat_sector) noexcept;
    void build_dir() noexcept;
    void build_fsinfo() noexcept;
    [[nodiscard]] std::uint32_t clusters_for(std::uint64_t bytes) const noexcept;
    [[nodiscard]] static constexpr std::uint32_t fat_sector_of(std::uint32_t cluster) noexcept {
        return cluster / static_cast<std::uint32_t>(kSector / 4);
    }

    std::span<std::uint8_t> ring_;
    std::span<std::uint8_t> meta_;
    Fat32 fs_{};
    LogPlan plan_{};
    State state_{State::Off};

    std::array<std::uint8_t, kSector> dir_original_{};
    std::array<std::uint8_t, kSector> fat_first_original_{}; // the FAT sector of the run's start
    std::array<std::uint8_t, kSector> fat_last_original_{};  // and of its end
    std::array<std::uint8_t, kSector> fsinfo_original_{};
    bool has_fsinfo_{};

    std::uint64_t head_{}; // bytes taken
    std::uint64_t tail_{}; // bytes written to the card, a whole number of sectors until the end
    bool padded_{};        // the last sector's spare bytes have been zeroed
    std::uint32_t recorded_size_{};     // the size in the folder
    std::uint32_t recorded_clusters_{}; // the clusters chained in the FAT
    std::uint32_t last_record_ms_{};
    std::uint32_t last_data_ms_{};
    bool fsinfo_marked_{}; // FSInfo's free count has been marked unknown for this log

    // The record being written.
    Stage stage_{Stage::None};
    bool final_{};
    std::uint32_t target_size_{};
    std::uint32_t target_clusters_{};
    std::uint32_t fat_sector_{}; // the FAT sector being written, and its copy
    std::uint8_t fat_copy_{};
    std::uint32_t fat_end_{}; // the last FAT sector the record writes

    // The write in flight: data of `in_flight_sectors_` sectors, or the record's current stage.
    bool in_flight_{};
    bool in_flight_data_{};
    std::size_t in_flight_sectors_{};
};

} // namespace fw
