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
// so short, never one that claims more than is there. Once a second has gone, that comes before
// more data, however much is waiting, so that a slow card's file is kept up too.
//
// A write the card doesn't take is sent again: the same sectors, which leaves the card as if
// the first had worked. After LogFileWriter::kMostRetries failures in a row the log has failed.
// It keeps what the FAT and the folder last said of it, and close() makes way for the next.
//
// Reading waits for the card, a millisecond or two a sector. What is on the card decides how
// many sectors that is, and a card may hold anything, so nothing here reads without a limit:
// a folder is at most kMostFolderSectors long, a file's chain at most the volume's clusters.
// And finding the volume and getting the next log ready, which the loop does by itself when a
// card is started and after every flight, are done a sector at a time (VolumeFinder, LogPlanner,
// LogFileWriter::prepare_step), so the loop goes round in between.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace fw {

inline constexpr std::size_t kSector = 512;
// Room for one sector: where a sector is read to, or written from. Its size is part of the
// type, so a buffer that is too small doesn't compile.
using SectorBuffer = std::span<std::uint8_t, kSector>;

// Reads a sector, waiting: the card while disarmed, or a file in the tests.
class SectorDevice {
public:
    SectorDevice(const SectorDevice&) = delete;
    SectorDevice& operator=(const SectorDevice&) = delete;
    SectorDevice(SectorDevice&&) = delete;
    SectorDevice& operator=(SectorDevice&&) = delete;

    virtual bool read(std::uint32_t lba, SectorBuffer out) = 0;

protected:
    SectorDevice() = default;
    ~SectorDevice() = default;
};

// Writes whole sectors in the background: the card while flying.
class AsyncSectorDevice {
public:
    enum class State : std::uint8_t {
        Idle,   // nothing being written: the last write, if any, is on the card
        Busy,   // a write is going
        Failed, // the last write went wrong: what it held may or may not be on the card. Another
                // may be started, unless the device has given up, when start_write() refuses
    };

    AsyncSectorDevice(const AsyncSectorDevice&) = delete;
    AsyncSectorDevice& operator=(const AsyncSectorDevice&) = delete;
    AsyncSectorDevice(AsyncSectorDevice&&) = delete;
    AsyncSectorDevice& operator=(AsyncSectorDevice&&) = delete;

    // Starts writing `data`, which must stay as it is until poll() says Idle or Failed. False,
    // starting nothing, if it can't take a write.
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

// Finds the FAT32 volume a sector at a time: one filling the card, or the first partition of
// the card's partition table. Each step() reads one sector, three at most in all, and keeps
// nothing in `buffer` from one step to the next. There is no volume if the card has none, if it
// isn't FAT32 with 512-byte sectors, if its FATs aren't kept alike with the second the one in
// use (we read the first), or if a sector couldn't be read.
class VolumeFinder {
public:
    enum class State : std::uint8_t {
        Idle,    // nothing asked for
        Working, // step() it
        Done,    // volume() is the card's
        Failed,  // no volume
    };

    void start() noexcept;
    // Moves the finding on by one sector, if it is Working. Returns the new state.
    State step(SectorDevice& dev, SectorBuffer buffer) noexcept;
    // Nothing asked for any more, whatever it was doing: Idle. For when the card has gone.
    void stop() noexcept {
        state_ = State::Idle;
    }

    [[nodiscard]] State state() const noexcept {
        return state_;
    }
    // The volume, once Done.
    [[nodiscard]] const Fat32& volume() const noexcept {
        return fs_;
    }

private:
    enum class Stage : std::uint8_t { First, Partition, FsInfo };

    void first_sector(SectorBuffer buffer) noexcept;
    void boot_sector(SectorBuffer buffer) noexcept;
    // Takes the volume's first sector, in `buffer`: false if it isn't one we can use.
    bool take_boot_sector(SectorBuffer buffer) noexcept;

    State state_{State::Idle};
    Stage stage_{Stage::First};
    std::uint32_t start_{};  // the volume's first sector
    std::uint32_t fsinfo_{}; // FSInfo's sector within the volume, or 0 for none
    Fat32 fs_{};
};

// Finds the volume in one go, waiting for every sector: a VolumeFinder, stepped until it is
// done. For the tests and the tools; the firmware's loop steps a VolumeFinder itself.
[[nodiscard]] std::optional<Fat32> fat32_mount(SectorDevice& dev, SectorBuffer buffer) noexcept;

// The longest a folder can be: FAT32 allows one 65 536 entries, 16 to a sector. A folder that
// goes on past that isn't one (a chain of clusters that leads back into itself, say), and
// reading it stops there.
inline constexpr std::uint32_t kMostFolderSectors = 65'536 / 16;

// The top folder, read a sector at a time: each next() reads one sector, of the folder or of the
// FAT. For the functions and LogPlanner below.
class FolderWalk {
public:
    enum class Step : std::uint8_t {
        Entries, // `buffer` holds the folder's next sector, lba(): 16 entries of 32 bytes
        Moved,   // on to the folder's next cluster: nothing to look at yet
        End,     // the chain of clusters ended
        Failed,  // a sector couldn't be read, the chain is broken, or the folder is too long
    };

    void start(const Fat32& fs) noexcept;
    [[nodiscard]] Step next(SectorDevice& dev, SectorBuffer buffer) noexcept;
    // The sector the last Entries was.
    [[nodiscard]] std::uint32_t lba() const noexcept {
        return lba_;
    }

private:
    Fat32 fs_{};
    std::uint32_t cluster_{};
    std::uint32_t sector_{};       // which of the cluster's sectors is next
    std::uint32_t sectors_read_{}; // of the folder, so far
    std::uint32_t lba_{};
};

// A log in the top folder, named as Betaflight names its: LOG00001.BFL and up.
struct LogFile {
    std::uint32_t number{};
    std::uint32_t first_cluster{};
    std::uint32_t size{};
};

inline constexpr std::uint32_t kMostLogNumber = 99'999;

// The logs in the top folder, in the folder's order: from the `skip`th, as many as fit in `out`.
// Returns how many there are in all, or nothing if the folder couldn't be read.
[[nodiscard]] std::optional<std::size_t> fat32_logs(SectorDevice& dev, const Fat32& fs,
                                                    std::span<LogFile> out, SectorBuffer buffer,
                                                    std::size_t skip = 0) noexcept;

// The log numbered `number`, the first in the folder if several are: found in one pass over the
// folder. Nothing if there is none, or the folder couldn't be read.
[[nodiscard]] std::optional<LogFile> fat32_find_log(SectorDevice& dev, const Fat32& fs,
                                                    std::uint32_t number,
                                                    SectorBuffer buffer) noexcept;

// Reads one file, keeping its place in the cluster chain, so that reading straight through
// costs one FAT read for each cluster.
class FileReader {
public:
    void open(const Fat32& fs, const LogFile& file) noexcept;

    // Copies the file's bytes from `offset` into `out`, as many as there are up to its size:
    // returns how many (0 from its end on), or nothing on an error. `sector` is where they are
    // read to, and the reader remembers which sector it holds, so asking for the next bytes in the
    // same sector reads nothing. A file whose size, first cluster or chain can't be right for
    // the volume is an error, not a longer read. After an error it keeps its place in the chain,
    // so asking again goes on from there.
    //
    // One call follows the chain kMostChainSteps clusters at most, and is an error past that:
    // so does asking again go on from there. Following a chain inside a FAT sector that is
    // already held reads nothing, so no limit on reading stops it, and a chain that leads back
    // into itself, with a size to match, could be followed for a second and more.
    [[nodiscard]] std::optional<std::size_t> read(SectorDevice& dev, std::uint32_t offset,
                                                  std::span<std::uint8_t> out, SectorBuffer sector,
                                                  SectorBuffer fat_buffer) noexcept;
    // 128 MiB of a file with a real card's 32 KiB clusters: reading straight through takes a
    // step a cluster, so only a read from far beyond the last one comes near it.
    static constexpr std::uint32_t kMostChainSteps = 4096;

private:
    bool follow_chain(SectorDevice& dev, std::uint32_t want, SectorBuffer fat_buffer,
                      std::uint32_t& steps) noexcept;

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
// A run is taken only if it is at least this long (8 MiB with 32 KiB clusters, three minutes and
// more), or the longest on the whole card.
inline constexpr std::uint32_t kLeastRunClusters = 256;

// Plans the next log a sector at a time: reads the top folder for a free entry and the highest
// log number, then the FAT, from `from_cluster` on, for a run of free clusters. Each step() reads
// one sector, and keeps nothing in `buffer` from one step to the next, so the buffer may be used
// for other things in between. At most kMostFolderSectors of the folder (and a FAT sector for
// each of its clusters), and then the FAT once through at most: it stops at the first run that
// is long enough, and a card with none takes a sector more than its FAT has.
class LogPlanner {
public:
    enum class State : std::uint8_t {
        Idle,    // nothing asked for
        Working, // step() it
        Done,    // plan() is the next log's
        Failed,  // no plan: the card couldn't be read, the folder is full (Betaflight's logs, and
                 // ours, go only in the top folder) or broken, the numbers have run out, or no
                 // cluster is free
    };

    void start(const Fat32& fs, std::uint32_t from_cluster) noexcept;
    // Moves the planning on by one sector, if it is Working. Returns the new state.
    State step(SectorDevice& dev, SectorBuffer buffer) noexcept;
    // Nothing asked for any more, whatever it was doing: Idle. For when the card has gone.
    void stop() noexcept {
        state_ = State::Idle;
    }

    [[nodiscard]] State state() const noexcept {
        return state_;
    }
    // The plan, once Done.
    [[nodiscard]] const LogPlan& plan() const noexcept {
        return plan_;
    }

private:
    void folder_step(SectorDevice& dev, SectorBuffer buffer) noexcept;
    void folder_done() noexcept;
    void run_step(SectorDevice& dev, SectorBuffer buffer) noexcept;
    void run_done() noexcept;
    // Takes the next cluster's FAT entry: true once a run long enough has ended, or one as long
    // as wanted has been found.
    bool take(std::uint32_t cluster, std::uint32_t entry) noexcept;

    Fat32 fs_{};
    State state_{State::Idle};
    LogPlan plan_{};

    // The folder: its free entry and highest log number.
    bool in_folder_{};
    FolderWalk walk_{};
    std::uint32_t highest_{};
    bool free_found_{};

    // The FAT: from `first_` to the last cluster, then round from cluster 2 up to `first_`.
    std::uint32_t first_{};
    bool round_{};
    std::uint32_t next_{}; // the next cluster to look at, and one past the last of this round
    std::uint32_t end_{};
    std::uint32_t run_start_{}; // the run of free clusters being counted
    std::uint32_t run_length_{};
    std::uint32_t best_start_{}; // and the longest seen
    std::uint32_t best_length_{};
};

// Plans the next log in one go, waiting for every sector: LogPlanner, stepped until it is done.
// For the tests and the tools; the firmware's loop steps a LogPlanner itself.
[[nodiscard]] std::optional<LogPlan> fat32_plan_log(SectorDevice& dev, const Fat32& fs,
                                                    std::uint32_t from_cluster,
                                                    SectorBuffer buffer) noexcept;

// Writes one log in the background (see the top of this file).
class LogFileWriter {
public:
    enum class State : std::uint8_t {
        Off,       // no log: prepare() to get one ready
        Preparing, // start_prepare() was called: prepare_step() it
        Ready,     // prepared: begin() starts it
        Logging,   // taking bytes
        Ending,    // end() was called: writing what is left, then the FAT, the folder and FSInfo
        Done,      // the log is whole on the card: close() it, and prepare() the next
        Failed,    // the card failed, again and again: nothing more is written of this log.
                   // close() it, and prepare() the next
    };

    // `ring` takes the log's bytes before they go to the card, and `meta` is a sector for the
    // FAT's, the folder's and FSInfo's sectors as they are written: both where the card's DMA
    // reaches. Of `ring`, a whole number of sectors is used: what is left over is not.
    LogFileWriter(std::span<std::uint8_t> ring, SectorBuffer meta) noexcept;

    // Gets a log ready, while disarmed: reads the sectors it will change, four at most, one each
    // prepare_step(). The state is Preparing until the last, then Ready; or Off if the card
    // couldn't be read or the plan has no clusters.
    void start_prepare(const Fat32& fs, const LogPlan& plan) noexcept;
    void prepare_step(SectorDevice& dev) noexcept;
    // The same in one go, waiting for every sector: true if it is Ready. For the tests and the
    // tools.
    [[nodiscard]] bool prepare(SectorDevice& dev, const Fat32& fs, const LogPlan& plan) noexcept;
    void begin(std::uint32_t now_ms) noexcept;
    // Finished with a log that is Done or Failed: Off again, for the next.
    void close() noexcept;
    // Gives up a log that is being got ready or is Ready, when its card has gone: Off. Nothing
    // of it is on the card, which is written only from begin() on.
    void abandon() noexcept;

    // How many more bytes append() takes now: what the ring has room for, and no more than the
    // run of clusters holds.
    [[nodiscard]] std::size_t room() const noexcept;
    // How many more bytes the file itself takes, however much the ring holds: what is left of
    // its run of clusters. It only goes down: a log with none left takes no more, ever.
    // 0 unless Logging.
    [[nodiscard]] std::uint64_t file_room() const noexcept;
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
    // Clusters the log took, as the FAT says: where the next log's run starts.
    [[nodiscard]] std::uint32_t clusters_used() const noexcept;
    // Writes sent again because the card didn't take them, since the log began.
    [[nodiscard]] std::uint32_t retries() const noexcept {
        return retries_;
    }

    // Sectors in a write of the log's bytes: at least kLeastChunk unless ending or the bytes
    // have waited kMostWaitMs, and at most kMostChunk.
    static constexpr std::size_t kLeastChunk = 16;
    static constexpr std::size_t kMostChunk = 64;
    static constexpr std::uint32_t kMostWaitMs = 500;
    // How often the FAT and the folder are brought up to date.
    static constexpr std::uint32_t kRecordEveryMs = 1000;
    // How many times in a row a write is sent again before the log is given up. Betaflight
    // starts its card afresh after 8 failures in a row (sdcard_sdio_baremetal.c); each of ours
    // can take the card two seconds, and the ring holds three seconds of log.
    static constexpr std::uint32_t kMostRetries = 3;

private:
    // A record: the FAT's sectors from the one with the new last cluster down to the one with
    // the last cluster recorded (each copy of the FAT), then the folder's sector, then FSInfo's.
    // One write at a time, of data that is already on the card; the next is chosen as the last
    // is done.
    enum class Stage : std::uint8_t { None, Fat, Dir, FsInfo };

    void start_record(bool final) noexcept;
    bool start_meta(AsyncSectorDevice& dev) noexcept;
    // Sees whether the write in flight is done: true if so (and the next may start).
    bool finish_write(AsyncSectorDevice& dev) noexcept;
    // A write went wrong, or wouldn't start. Nothing has moved on, so the next poll() sends
    // the same again, until it has happened too often in a row.
    void write_failed() noexcept;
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
    SectorBuffer meta_;
    Fat32 fs_{};
    LogPlan plan_{};
    State state_{State::Off};

    std::array<std::uint8_t, kSector> dir_original_{};
    std::array<std::uint8_t, kSector> fat_first_original_{}; // the FAT sector of the run's start
    std::array<std::uint8_t, kSector> fat_last_original_{};  // and of its end
    std::array<std::uint8_t, kSector> fsinfo_original_{};
    bool has_fsinfo_{};
    std::uint8_t prepare_stage_{}; // which of those prepare_step() reads next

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
    std::uint32_t fat_end_{}; // the last FAT sector the record writes: its lowest

    // The write in flight: data of `in_flight_sectors_` sectors, or the record's current stage.
    bool in_flight_{};
    bool in_flight_data_{};
    std::size_t in_flight_sectors_{};
    std::uint32_t failed_in_a_row_{};
    std::uint32_t retries_{};
};

} // namespace fw
