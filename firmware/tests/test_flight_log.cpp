// The flight log (fw/flight_log.hpp): what a frame holds, in Betaflight's units and on its axes,
// and when a log begins and ends. A whole log decoded by Betaflight's own decoder is in
// scripts/check-flight-log.sh.

#include "memory_card.hpp"

#include <fw/fat32.hpp>
#include <fw/flight_log.hpp>
#include <proto/dshot.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace {

using Three = std::array<std::int32_t, 3>;
using Four = std::array<std::int32_t, 4>;

fw::FlightLogStep step_of(const fc::State& s, const fc::RcInput& rc, std::uint32_t time_us = 0) {
    return {.time_us = time_us,
            .state = &s,
            .rc = &rc,
            .motors = {0.0F, 0.055F, 1.0F, 0.5F},
            .battery_mv = 25004,
            .link_ok = true};
}

// A card with a log ready on it.
struct Card {
    test::MemoryCard card;
    std::array<std::uint8_t, fw::kSector> sector{};
    std::array<std::uint8_t, fw::kSector> fat{};
    std::vector<std::uint8_t> ring = std::vector<std::uint8_t>(64 * fw::kSector);
    std::array<std::uint8_t, fw::kSector> meta{};
    fw::Fat32 fs{};
    fw::LogFileWriter writer{ring, meta};

    // `most_clusters`: the most room the log is given, in clusters (a sector each here).
    explicit Card(std::uint32_t most_clusters = fw::kMostRunClusters) {
        (void)test::format(card);
        fs = fw::fat32_mount(card, sector).value();
        auto plan = fw::fat32_plan_log(card, fs, fs.next_free_hint, sector);
        REQUIRE(plan);
        plan->run_clusters = std::min(plan->run_clusters, most_clusters);
        REQUIRE(writer.prepare(card, fs, *plan));
    }

    // Polls the writer until the log is on the card, and reads it back.
    std::string finish() {
        test::SlowCard slow{card, 1};
        for (std::uint32_t now = 0;
             now < 100'000 && writer.state() == fw::LogFileWriter::State::Ending; ++now) {
            writer.poll(slow, now);
        }
        REQUIRE(writer.state() == fw::LogFileWriter::State::Done);
        std::array<fw::LogFile, 1> logs{};
        REQUIRE(fw::fat32_logs(card, fs, logs, sector) == std::optional<std::size_t>{1});
        fw::FileReader r;
        r.open(fs, logs[0]);
        std::vector<std::uint8_t> bytes(logs[0].size);
        REQUIRE(r.read(card, 0, bytes, sector, fat) == std::optional<std::size_t>{bytes.size()});
        return {bytes.begin(), bytes.end()};
    }
};

// Steps the log through `armed` steps between two disarmed ones, ending in `end`.
void fly(fw::FlightLog& log, fc::State& s, const fc::RcInput& rc, int armed, fc::ArmState last,
         fc::ArmBlock end_block = fc::ArmBlock::SwitchOff) {
    const fc::Config cfg;
    s.arm_state = fc::ArmState::Disarmed;
    log.step(step_of(s, rc), cfg, 0);
    for (int i = 0; i < armed; ++i) {
        s.arm_state = i + 1 == armed ? last : fc::ArmState::Armed;
        log.step(step_of(s, rc, static_cast<std::uint32_t>(1000 * (i + 1))), cfg,
                 static_cast<std::uint32_t>(i + 1));
    }
    s.arm_state = fc::ArmState::Disarmed;
    s.arm_block = end_block;
    log.step(step_of(s, rc), cfg, static_cast<std::uint32_t>(armed + 1));
}

// The disarm event's reason: the byte after 'E' 15, just before the end of the log.
int disarm_reason(const std::string& log) {
    const std::string end = std::string("E\xFF") + "End of log" + '\0';
    REQUIRE(log.size() > end.size() + 3);
    REQUIRE(log.substr(log.size() - end.size()) == end);
    const std::string disarm = log.substr(log.size() - end.size() - 3, 3);
    REQUIRE(disarm[0] == 'E');
    REQUIRE(disarm[1] == 15);
    return disarm[2];
}

} // namespace

TEST_CASE("Flight log: a frame in Betaflight's units, on its axes") {
    fc::State s;
    s.pid[0] = {.p = 0.1F, .i = 0.02F, .d = -0.003F, .f = 0.05F};
    s.pid[1] = {.p = 0.2F, .f = 0.01F};
    s.pid[2] = {.p = 0.3F, .f = -0.004F};
    s.rate_setpoint_dps = {.x = 100.0F, .y = -50.0F, .z = 20.0F};
    s.command.throttle = 0.4F;
    s.gyro_dps = {.x = 10.0F, .y = 20.0F, .z = 30.0F};
    s.gyro_raw_dps = {.x = 11.0F, .y = 21.0F, .z = 31.0F};
    s.accel_g = {.x = 0.0F, .y = 0.0F, .z = -1.0F};
    fc::RcInput rc;
    rc.roll = 0.5F;
    rc.pitch = 0.5F;
    rc.yaw = 0.5F;
    rc.throttle = 0.3F;
    const auto m = fw::flight_log_frame(7, step_of(s, rc, 123456));
    CHECK(m.iteration == 7);
    CHECK(m.time_us == 123456);
    // Roll as ours; pitch and yaw the other way: Betaflight's y points left and its z up. 1000
    // is the mixer's whole range.
    CHECK(m.p == Three{100, -200, -300});
    CHECK(m.i[0] == 20);
    CHECK(m.d[0] == -3);
    CHECK(m.f == Three{50, -10, 4});
    // The sticks times 500, its yaw negative to the right; the throttle 1000 .. 2000.
    CHECK(m.rc_command == Four{250, 250, -250, 1300});
    CHECK(m.setpoint == Four{100, 50, -20, 400});
    CHECK(m.vbat_cv == 2500);
    CHECK(m.gyro == Three{10, -20, -30});
    CHECK(m.gyro_raw == Three{11, -21, -31});
    CHECK(m.acc == Three{0, 0, 2048}); // level and still: 1 g up, Betaflight's z
    // DShot's values: stopped, the idle, full, half.
    CHECK(m.motor == Four{0, 158, 2047, proto::dshot_throttle(0.5F)});
}

TEST_CASE("Flight log: the slow fields say angle mode, failsafe and the link") {
    fc::State s;
    const fc::RcInput rc;
    s.mode = fc::Mode::Angle;
    s.arm_state = fc::ArmState::Armed;
    auto step = step_of(s, rc);
    auto slow = fw::flight_log_slow(step);
    CHECK(slow.flight_mode_flags == proto::kBlackboxAngleMode);
    CHECK(slow.failsafe_phase == proto::kBlackboxFailsafeIdle);
    CHECK(slow.rx_signal_received);
    s.arm_state = fc::ArmState::Failsafe;
    step.link_ok = false;
    slow = fw::flight_log_slow(step);
    CHECK(slow.flight_mode_flags == (proto::kBlackboxAngleMode | proto::kBlackboxFailsafeMode));
    CHECK(slow.failsafe_phase == proto::kBlackboxFailsafeRxLossDetected);
    CHECK_FALSE(slow.rx_signal_received);
}

TEST_CASE("Flight log: the header names Betaflight 4.5's format, and the settings in its numbers") {
    fc::Config cfg;
    // betaflight-tune.txt's roll: Betaflight's P 45, I 80, D 30.
    cfg.rates.roll.kp = 0.00144F;
    cfg.rates.roll.ki = 0.0196F;
    cfg.rates.roll.kd = 0.000016F;
    // Betaflight's own F, 120, 125 and 120, through its scale: x 0.013754 x 0.01 / 1000.
    cfg.rates.roll.kf = 0.0000165F;
    cfg.rates.pitch.kf = 0.0000172F;
    cfg.rates.yaw.kf = 0.0000165F;
    std::array<std::uint8_t, 4096> out{};
    proto::BlackboxHeader h{out};
    fw::flight_log_header(h, cfg, "0.1.0", "TBS-LUCID-H7", 25004);
    REQUIRE(h.ok());
    const std::string text(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(h.size()));
    for (const char* line :
         {"H Product:Blackbox flight data recorder by Nicholas Sherlock\n",
          "H Firmware type:Cleanflight\n",
          "H Firmware revision:drone-project 0.1.0 (as Betaflight 4.5.0) TBS-LUCID-H7\n",
          "H rollPID:45,80,30\n",
          "H rates_type:3\n",
          "H rc_rates:7,7,7\n",
          "H rates:67,67,67\n",
          "H rc_expo:0,0,0\n",
          "H looptime:1000\n",
          "H vbatref:2500\n",
          "H motorOutput:48,2047\n",
          "H gyro_scale:0x3f800000\n",
          "H gyro_lpf1_static_hz:60\n",
          "H acc_lpf_hz:2500\n",
          "H dshot_idle_value:550\n",
          "H ff_weight:120,125,120\n",
          "H feedforward_averaging:1\n",
          "H feedforward_smooth_factor:65\n",
          "H feedforward_jitter_factor:7\n",
          "H feedforward_boost:15\n",
          "H feedforward_max_rate_limit:90\n",
          "H iterm_relax:1\n",
          "H iterm_relax_type:1\n",
          "H iterm_relax_cutoff:15\n",
          "H tpa_mode:1\n",
          "H tpa_rate:65\n",
          "H tpa_breakpoint:1350\n",
          "H rc_smoothing:1\n",
          "H rc_smoothing_auto_factor:30\n",
          "H rc_smoothing_auto_factor_throttle:30\n"}) {
        CAPTURE(line);
        CHECK(text.find(line) != std::string::npos);
    }
    INFO("the header is " << h.size() << " bytes");
    CHECK(h.size() < 3072); // the room the firmware keeps for it (FlightLog::header_)
}

TEST_CASE("Flight log: the header says I-term relax is off when it has no cut-off") {
    fc::Config cfg;
    cfg.rates.iterm_relax_cutoff_hz = 0.0F;
    std::array<std::uint8_t, 4096> out{};
    proto::BlackboxHeader h{out};
    fw::flight_log_header(h, cfg, "0.1.0", "TBS-LUCID-H7", 25004);
    REQUIRE(h.ok());
    const std::string text(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(h.size()));
    CHECK(text.find("H iterm_relax:0\n") != std::string::npos);
}

TEST_CASE("Flight log: arming begins a log, each armed step adds a frame, disarming ends it") {
    Card c;
    fw::FlightLog log{c.writer, "0.1.0", "TBS-LUCID-H7"};
    fc::State s;
    const fc::RcInput rc;
    const fc::Config cfg;
    log.step(step_of(s, rc), cfg, 0);
    CHECK_FALSE(log.logging());
    CHECK(c.writer.state() == fw::LogFileWriter::State::Ready);
    s.arm_state = fc::ArmState::Armed;
    log.step(step_of(s, rc, 1000), cfg, 1);
    CHECK(log.logging());
    const std::uint32_t after_one = c.writer.taken();
    log.step(step_of(s, rc, 2000), cfg, 2);
    CHECK(c.writer.taken() > after_one);
    s.arm_state = fc::ArmState::Disarmed;
    s.arm_block = fc::ArmBlock::SwitchOff;
    log.step(step_of(s, rc, 3000), cfg, 3);
    CHECK_FALSE(log.logging());
    CHECK(c.writer.state() == fw::LogFileWriter::State::Ending);
    const std::string file = c.finish();
    CHECK(file.starts_with("H Product:Blackbox flight data recorder by Nicholas Sherlock\n"));
    CHECK(disarm_reason(file) == 4); // the switch
    CHECK(log.dropped() == 0);
}

TEST_CASE("Flight log: at eight steps a frame, seven steps in eight add nothing, and the header "
          "says so") {
    Card c;
    fw::FlightLog log{c.writer, "0.1.0", "TBS-LUCID-H7", 8};
    fc::State s;
    const fc::RcInput rc;
    const fc::Config cfg;
    log.step(step_of(s, rc), cfg, 0);
    s.arm_state = fc::ArmState::Armed;
    // The step that arms: the header and the first frame. Then a frame at every eighth.
    int frames = 0;
    std::uint32_t taken = 0;
    for (std::uint32_t i = 0; i < 80; ++i) {
        log.step(step_of(s, rc, 125 * i), cfg, i / 8);
        if (c.writer.taken() != taken) {
            CHECK(i % 8 == 0);
            ++frames;
        }
        taken = c.writer.taken();
    }
    CHECK(frames == 10);
    s.arm_state = fc::ArmState::Disarmed;
    s.arm_block = fc::ArmBlock::SwitchOff;
    log.step(step_of(s, rc, 125 * 80), cfg, 10);
    const std::string file = c.finish();
    CHECK(file.find("H I interval:256\nH P interval:1/8\n") != std::string::npos);
    CHECK(disarm_reason(file) == 4);
    CHECK(log.dropped() == 0);
}

TEST_CASE("Flight log: a header built ahead makes the same log as one built by the arming step") {
    const fc::RcInput rc;
    std::string built_ahead;
    {
        Card c;
        fw::FlightLog log{c.writer, "0.1.0", "TBS-LUCID-H7"};
        CHECK_FALSE(log.prepared_for(0));
        log.prepare(fc::Config{}, 0);
        CHECK(log.prepared_for(0));
        CHECK_FALSE(log.prepared_for(1));
        fc::State s;
        fly(log, s, rc, 50, fc::ArmState::Armed);
        built_ahead = c.finish();
    }
    Card c;
    fw::FlightLog log{c.writer, "0.1.0", "TBS-LUCID-H7"};
    fc::State s;
    fly(log, s, rc, 50, fc::ArmState::Armed);
    CHECK(log.prepared_for(0)); // the arming step built it
    const std::string built_then = c.finish();
    CHECK(built_ahead == built_then);
    // The battery's line, the one that can't be built ahead, is there, as it was on arming.
    CHECK(built_ahead.find("H vbatref:2500\n") != std::string::npos);
}

TEST_CASE("Flight log: a header built for other settings isn't used") {
    Card c;
    fw::FlightLog log{c.writer, "0.1.0", "TBS-LUCID-H7"};
    fc::Config before;
    before.gyro_cutoff_hz = 60.0F;
    log.prepare(before, 3);
    // A setting is changed, and the controller counts it: its config_version goes from 3 to 4.
    fc::Config now = before;
    now.gyro_cutoff_hz = 90.0F;
    fc::State s;
    const fc::RcInput rc;
    auto step = step_of(s, rc);
    step.config_version = 4;
    log.step(step, now, 0);
    s.arm_state = fc::ArmState::Armed;
    log.step(step, now, 1);
    CHECK(log.prepared_for(4));
    s.arm_state = fc::ArmState::Disarmed;
    s.arm_block = fc::ArmBlock::SwitchOff;
    log.step(step, now, 2);
    const std::string file = c.finish();
    CHECK(file.find("H gyro_lpf1_static_hz:90\n") != std::string::npos);
    CHECK(file.find("H gyro_lpf1_static_hz:60\n") == std::string::npos);
}

TEST_CASE("Flight log: why it disarmed: failsafe, or runaway takeoff") {
    const fc::RcInput rc;
    {
        Card c;
        fw::FlightLog log{c.writer, "0.1.0", "TBS-LUCID-H7"};
        fc::State s;
        fly(log, s, rc, 50, fc::ArmState::Failsafe);
        CHECK(disarm_reason(c.finish()) == 1);
    }
    {
        Card c;
        fw::FlightLog log{c.writer, "0.1.0", "TBS-LUCID-H7"};
        fc::State s;
        fly(log, s, rc, 50, fc::ArmState::Armed, fc::ArmBlock::RunawayTakeoff);
        CHECK(disarm_reason(c.finish()) == 6);
    }
}

TEST_CASE("Flight log: with no log ready, arming logs nothing") {
    std::vector<std::uint8_t> ring(8 * fw::kSector);
    std::array<std::uint8_t, fw::kSector> meta{};
    fw::LogFileWriter writer{ring, meta}; // never prepared: no card
    fw::FlightLog log{writer, "0.1.0", "TBS-LUCID-H7"};
    fc::State s;
    const fc::RcInput rc;
    s.arm_state = fc::ArmState::Armed;
    log.step(step_of(s, rc), fc::Config{}, 0);
    CHECK_FALSE(log.logging());
    CHECK(writer.taken() == 0);
}

TEST_CASE("Flight log: frames that don't fit are left out and counted") {
    // The card never finishes a write: the ring fills, and then frames are dropped.
    Card c;
    fw::FlightLog log{c.writer, "0.1.0", "TBS-LUCID-H7"};
    test::SlowCard stalled{c.card, 1'000'000};
    fc::State s;
    const fc::RcInput rc;
    const fc::Config cfg;
    s.arm_state = fc::ArmState::Armed;
    for (std::uint32_t i = 0; i < 2000; ++i) {
        log.step(step_of(s, rc, i * 1000), cfg, i);
        c.writer.poll(stalled, i);
    }
    CHECK(log.logging());
    CHECK(log.dropped() > 0);
    CHECK(c.writer.room() < proto::kBlackboxMaxFrame);
    CHECK_FALSE(log.full()); // the card is behind: the log itself has room
}

namespace {

// One armed step of a flight, a millisecond after the last, with a card that keeps up.
struct Flight {
    fw::FlightLog& log;
    Card& card;
    test::SlowCard slow{card.card, 1};
    fc::State state{};
    fc::RcInput rc{};
    fc::Config cfg{};
    std::uint32_t ms{};

    void step() {
        log.step(step_of(state, rc, ms * 1000), cfg, ms);
        card.writer.poll(slow, ms);
        ++ms;
    }
    void steps(int n) {
        for (int i = 0; i < n; ++i) {
            step();
        }
    }
};

} // namespace

TEST_CASE("Flight log: a log that has used up its room is full, and each frame after is left out") {
    // 40 sectors of room: the header and a few hundred frames.
    Card c{40};
    fw::FlightLog log{c.writer, "0.1.0", "TBS-LUCID-H7"};
    Flight f{.log = log, .card = c};
    CHECK_FALSE(log.full()); // not begun
    f.state.arm_state = fc::ArmState::Armed;
    f.steps(10);
    CHECK_FALSE(log.full());
    CHECK(log.dropped() == 0);
    f.steps(3000);
    REQUIRE(log.full());
    CHECK(c.writer.file_room() < proto::kBlackboxMaxFrame);

    // It stays full for as long as it is armed.
    const std::uint32_t before = log.dropped();
    const std::uint32_t taken = c.writer.taken();
    f.steps(500);
    CHECK(log.dropped() == before + 500);
    CHECK(c.writer.taken() == taken);
    CHECK(log.full());
}

TEST_CASE("Flight log: a full log is ended as any other, and is a whole file of its room's size") {
    Card c{40};
    fw::FlightLog log{c.writer, "0.1.0", "TBS-LUCID-H7"};
    Flight f{.log = log, .card = c};
    f.state.arm_state = fc::ArmState::Armed;
    f.steps(3000);
    REQUIRE(log.full());
    f.state.arm_state = fc::ArmState::Disarmed;
    f.state.arm_block = fc::ArmBlock::SwitchOff;
    f.step();
    CHECK_FALSE(log.full()); // it is finishing
    const std::string file = c.finish();
    CHECK(file.starts_with("H Product:Blackbox flight data recorder by Nicholas Sherlock\n"));
    CHECK(file.size() <= 40U * fw::kSector);
    CHECK(file.size() > (39U * fw::kSector) - proto::kBlackboxMaxFrame);
}
