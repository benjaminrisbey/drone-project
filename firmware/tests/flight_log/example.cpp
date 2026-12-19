// A flight in the simulator, logged as the firmware logs one (fw::FlightLog) onto a FAT32 image
// file: for scripts/check-flight-log.sh, which checks the image with fsck.fat, reads the log back
// with a FAT reader of its own, and decodes it with Betaflight's blackbox_decode.
//
//   flight_log_example IMAGE SECONDS
//
// IMAGE is a FAT32 volume (mkfs.fat makes one). One log is added to it, as the next LOGnnnnn.BFL:
// a second and a half on the ground for the gyro, armed, a climb, then SECONDS of hovering with
// the sticks going round in circles, and disarmed. The card's writes take a while, as a real
// card's do. It prints the log's number and size.

#include <fw/fat32.hpp>
#include <fw/flight_log.hpp>
#include <sim/simulation.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <span>
#include <vector>

namespace {

class ImageFile final : public fw::SectorDevice {
public:
    explicit ImageFile(std::FILE* f) : f_{f} {}

    bool read(std::uint32_t lba, fw::SectorBuffer out) override {
        return std::fseek(f_, static_cast<long>(lba) * 512L, SEEK_SET) == 0 &&
               std::fread(out.data(), 1, out.size(), f_) == out.size();
    }
    bool write(std::uint32_t lba, std::span<const std::uint8_t> data) {
        return std::fseek(f_, static_cast<long>(lba) * 512L, SEEK_SET) == 0 &&
               std::fwrite(data.data(), 1, data.size(), f_) == data.size();
    }

private:
    std::FILE* f_;
};

// Writes in the background: each write is done three polls after it starts.
class SlowImage final : public fw::AsyncSectorDevice {
public:
    explicit SlowImage(ImageFile& file) : file_{file} {}

    bool start_write(std::uint32_t lba, std::span<const std::uint8_t> data) override {
        lba_ = lba;
        data_ = data;
        left_ = 3;
        return true;
    }
    State poll() override {
        if (left_ < 0) {
            return State::Idle;
        }
        if (left_-- > 0) {
            return State::Busy;
        }
        return file_.write(lba_, data_) ? State::Idle : State::Failed;
    }

private:
    ImageFile& file_;
    std::uint32_t lba_{};
    std::span<const std::uint8_t> data_;
    int left_{-1};
};

} // namespace

int main(int argc, char** argv) {
    const std::span args{argv, static_cast<std::size_t>(argc)};
    if (args.size() != 3) {
        std::fputs("usage: flight_log_example IMAGE SECONDS\n", stderr);
        return 2;
    }
    std::FILE* f = std::fopen(args[1], "r+b");
    if (f == nullptr) {
        std::perror(args[1]);
        return 1;
    }
    const float seconds = std::strtof(args[2], nullptr);
    ImageFile image{f};
    SlowImage slow{image};

    std::array<std::uint8_t, fw::kSector> sector{};
    const auto fs = fw::fat32_mount(image, sector);
    if (!fs) {
        std::fputs("not a FAT32 volume\n", stderr);
        return 1;
    }
    std::vector<std::uint8_t> ring(256 * fw::kSector);
    std::array<std::uint8_t, fw::kSector> meta{};
    fw::LogFileWriter writer{ring, meta};
    // After the logs already there, as the firmware goes on from the last.
    std::vector<fw::LogFile> logs(64);
    std::uint32_t from = fs->next_free_hint;
    if (const auto n = fw::fat32_logs(image, *fs, logs, sector)) {
        for (std::size_t i = 0; i < std::min(*n, logs.size()); ++i) {
            const std::uint32_t clusters =
                (logs[i].size + fs->cluster_bytes() - 1U) / fs->cluster_bytes();
            from = std::max(from, logs[i].first_cluster + clusters);
        }
    }
    const auto plan = fw::fat32_plan_log(image, *fs, from, sector);
    if (!plan || !writer.prepare(image, *fs, *plan)) {
        std::fputs("no room for a log\n", stderr);
        return 1;
    }
    fw::FlightLog log{writer, "0.1.0", "TBS-LUCID-H7"};

    sim::SimState s;
    fc::RcInput rc;
    rc.link_ok = true;
    rc.mode = fc::Mode::Acro;
    const auto hover = sim::hover_command(s.quad.params());
    const int steps = static_cast<int>((2.5F + seconds + 1.0F) * 1000.0F);
    for (int i = 0; i < steps; ++i) {
        const float t = static_cast<float>(i) * 0.001F;
        if (t >= 1.5F) {
            rc.arm_switch = true;
        }
        if (t >= 1.6F && t < 2.5F) {
            rc.throttle = hover + 0.15F; // up
        } else if (t >= 2.5F && t < 2.5F + seconds) {
            const float w = 2.0F * std::numbers::pi_v<float> * 0.5F * (t - 2.5F);
            rc.throttle = hover;
            rc.roll = 0.3F * std::sin(w);
            rc.pitch = 0.3F * std::cos(w);
        } else if (t >= 2.5F + seconds) {
            rc.roll = 0.0F;
            rc.pitch = 0.0F;
            rc.throttle = 0.0F;
            rc.arm_switch = t < 2.5F + seconds + 0.5F;
        }
        (void)sim::step(s, rc, 0.001F);
        const fc::State& st = s.controller.state();
        const fw::FlightLogStep step{.time_us = static_cast<std::uint32_t>(s.time_us),
                                     .state = &st,
                                     .rc = &rc,
                                     .motors = st.motors.m,
                                     .battery_mv = 25000,
                                     .link_ok = true};
        const auto now_ms = static_cast<std::uint32_t>(i);
        log.step(step, s.controller.config(), now_ms);
        for (int p = 0; p < 4; ++p) {
            writer.poll(slow, now_ms);
        }
    }
    for (auto now = static_cast<std::uint32_t>(steps);
         writer.state() == fw::LogFileWriter::State::Ending; ++now) {
        writer.poll(slow, now);
    }
    std::fclose(f);
    if (writer.state() != fw::LogFileWriter::State::Done) {
        std::fputs("the log didn't finish\n", stderr);
        return 1;
    }
    std::printf("LOG%05u.BFL %u bytes, %u frames dropped\n", plan->number, writer.recorded(),
                log.dropped());
    return 0;
}
