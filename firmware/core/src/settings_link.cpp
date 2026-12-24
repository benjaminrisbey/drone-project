#include "fw/settings_link.hpp"

#include "fw/motor_direction.hpp"
#include "fw/settings.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace fw {

namespace {

// MOTORS carries each motor in tenths of a percent, as LIVE does.
constexpr float kTenthsOfPercent = 1000.0F;

std::uint16_t to_tenths_of_percent(float value) noexcept {
    const float scaled = std::round(value * kTenthsOfPercent);
    if (!(scaled == scaled)) { // NaN
        return 0;
    }
    return static_cast<std::uint16_t>(std::clamp(scaled, 0.0F, 65535.0F));
}

} // namespace

SettingsLink::SettingsLink(SettingsHost& host, std::string_view firmware_version,
                           std::string_view board_name, const fc::Config& saved) noexcept
    : host_{host}, firmware_version_{firmware_version}, board_name_{board_name}, saved_{saved} {}

std::size_t SettingsLink::on_byte(std::uint8_t byte, std::span<std::uint8_t> out) noexcept {
    if (!parser_.push(byte)) {
        return 0;
    }
    return handle(parser_.packet(), out);
}

std::size_t SettingsLink::handle(const proto::MspPacket& request,
                                 std::span<std::uint8_t> out) noexcept {
    if (request.direction != proto::MspDirection::Request) {
        return 0;
    }
    ++requests_;

    std::array<std::uint8_t, proto::kMspMaxData> data{};
    proto::ByteWriter reply{data};
    proto::ByteReader in{request.data};
    bool ok = false;
    switch (request.message) {
    case kMsgHello:
        ok = hello(reply);
        break;
    case kMsgLive:
        ok = live(reply);
        break;
    case kMsgFault:
        ok = fault(reply);
        break;
    case kMsgStartUp:
        ok = start_up(reply);
        break;
    case kMsgSetting:
        ok = setting(in, reply);
        break;
    case kMsgSet:
        ok = set(in, reply);
        break;
    case kMsgSave:
        if (start_save()) {
            return 0; // poll() answers, when the save has ended
        }
        break;
    case kMsgReset:
        ok = reset();
        break;
    case kMsgMotors:
        ok = motors(in, reply);
        break;
    case kMsgDirection:
        ok = direction(in, reply);
        break;
    case kMsgCalibrate:
        if (start_calibration()) {
            return 0; // poll() answers, when the measurement has ended
        }
        break;
    case kMsgLoader:
        ok = loader();
        break;
    case kMsgLogs:
        ok = logs(in, reply);
        break;
    case kMsgLogRead:
        ok = log_read(in, reply);
        break;
    default:
        break;
    }
    ok = ok && reply.ok();
    return proto::msp_encode(ok ? proto::MspDirection::Reply : proto::MspDirection::Refusal,
                             request.message,
                             ok ? reply.written() : std::span<const std::uint8_t>{}, out);
}

bool SettingsLink::unsaved() const noexcept {
    return save_lost_ || !same_settings(host_.config(), saved_);
}

bool SettingsLink::hello(proto::ByteWriter& reply) const noexcept {
    reply.u8(kSettingsListVersion);
    reply.u16(static_cast<std::uint16_t>(setting_count()));
    reply.text(firmware_version_);
    reply.text(board_name_);
    return true;
}

bool SettingsLink::live(proto::ByteWriter& reply) const noexcept {
    LiveData sample = host_.live();
    sample.unsaved = unsaved();
    encode_live(sample, reply);
    return true;
}

// Always the same size: the registers are 0 when the run before ended without a fault.
bool SettingsLink::fault(proto::ByteWriter& reply) const noexcept {
    const std::optional<FaultReport> report = host_.fault();
    const FaultReport registers = report.value_or(FaultReport{});
    reply.u8(report ? 1U : 0U);
    for (const std::uint32_t value : {registers.pc, registers.lr, registers.xpsr, registers.cfsr,
                                      registers.hfsr, registers.mmfar, registers.bfar}) {
        reply.u32(value);
    }
    return true;
}

// The parts that didn't start, a bit each, what became of the saved settings, and why the chip
// restarted.
bool SettingsLink::start_up(proto::ByteWriter& reply) const noexcept {
    const StartUp report = host_.start_up();
    reply.u16(report.failed());
    reply.u8(static_cast<std::uint8_t>(report.saved_settings));
    reply.u8(static_cast<std::uint8_t>(report.restarted_by));
    return true;
}

bool SettingsLink::setting(proto::ByteReader& request, proto::ByteWriter& reply) const noexcept {
    const std::uint16_t index = request.u16();
    const auto info = setting_info(index);
    if (!request.ok() || !info) {
        return false;
    }
    reply.u16(index);
    reply.f32(setting_value(host_.config(), index));
    reply.f32(info->lowest);
    reply.f32(info->highest);
    reply.f32(setting_default(index));
    reply.text(info->name);
    reply.text(info->unit);
    return true;
}

bool SettingsLink::set(proto::ByteReader& request, proto::ByteWriter& reply) noexcept {
    const std::uint16_t index = request.u16();
    const float value = request.f32();
    if (!request.ok() || !changes_allowed()) {
        return false;
    }
    fc::Config cfg = host_.config();
    const auto kept = set_setting(cfg, index, value);
    if (!kept) {
        return false;
    }
    host_.apply(cfg);
    reply.u16(index);
    reply.f32(*kept);
    return true;
}

bool SettingsLink::changes_allowed() const noexcept {
    return !saving_ && !calibrating_ && host_.changes_allowed();
}

bool SettingsLink::start_save() noexcept {
    if (!changes_allowed() || !host_.save(host_.config())) {
        return false;
    }
    saving_ = true;
    being_saved_ = host_.config();
    return true;
}

bool SettingsLink::start_calibration() noexcept {
    if (!changes_allowed() || !host_.start_accel_calibration()) {
        return false;
    }
    calibrating_ = true;
    return true;
}

// CALIBRATE's answer: a byte, how it ended (CalibrateResult). A measurement the host abandoned,
// or lost, is a refusal. So is one the quad was armed during: nothing is changed while armed.
std::size_t SettingsLink::end_calibration(std::span<std::uint8_t> out) noexcept {
    using State = fc::AccelCalibrator::State;
    const AccelCalibration measurement = host_.accel_calibration();
    if (measurement.state == State::Measuring) {
        return 0;
    }
    calibrating_ = false;
    std::optional<CalibrateResult> result;
    if (measurement.state == State::Moved) {
        result = CalibrateResult::Moved;
    } else if (measurement.state == State::NotLevel) {
        result = CalibrateResult::NotLevel;
    } else if (measurement.state == State::Done && host_.changes_allowed()) {
        fc::Config cfg = host_.config();
        cfg.accel_offset_g = measurement.offset_g;
        cfg.angle.trim_roll_deg = 0.0F;
        cfg.angle.trim_pitch_deg = 0.0F;
        host_.apply(cfg);
        result = CalibrateResult::Measured;
    }
    if (!result) {
        return proto::msp_encode(proto::MspDirection::Refusal, kMsgCalibrate, {}, out);
    }
    const std::array<std::uint8_t, 1> data{static_cast<std::uint8_t>(*result)};
    return proto::msp_encode(proto::MspDirection::Reply, kMsgCalibrate, data, out);
}

std::size_t SettingsLink::poll(std::span<std::uint8_t> out) noexcept {
    if (calibrating_) {
        return end_calibration(out);
    }
    if (!saving_) {
        return 0;
    }
    const SaveState state = host_.save_state();
    if (state == SaveState::Busy) {
        return 0;
    }
    saving_ = false;
    // Anything but Stored is a refusal, Idle too: a host with no save to tell of lost it.
    const bool stored = state == SaveState::Stored;
    if (stored) {
        saved_ = being_saved_;
    }
    // A save that began and didn't end well has erased what was stored before it: until one
    // works, nothing is saved, whatever saved_ says.
    save_lost_ = !stored;
    return proto::msp_encode(stored ? proto::MspDirection::Reply : proto::MspDirection::Refusal,
                             kMsgSave, {}, out);
}

bool SettingsLink::reset() noexcept {
    if (!changes_allowed()) {
        return false;
    }
    fc::Config cfg = host_.config();
    const fc::Config defaults{};
    for (std::size_t i = 0; i < setting_count(); ++i) {
        (void)set_setting(cfg, i, setting_value(defaults, i));
    }
    host_.apply(cfg);
    return true;
}

bool SettingsLink::motors(proto::ByteReader& request, proto::ByteWriter& reply) noexcept {
    std::array<float, 4> values{};
    for (float& value : values) {
        value = static_cast<float>(request.u16()) / kTenthsOfPercent;
    }
    if (!request.ok() || !changes_allowed()) {
        return false;
    }
    for (const float used : host_.test_motors(values)) {
        reply.u16(to_tenths_of_percent(used));
    }
    return true;
}

// The motor counts from 0, and the direction is 0 for the ESC's normal way or 1 for reversed:
// anything else is refused, not rounded to the nearest that would do.
bool SettingsLink::direction(proto::ByteReader& request, proto::ByteWriter& reply) noexcept {
    const std::uint8_t motor = request.u8();
    const std::uint8_t way = request.u8();
    if (!request.ok() || motor >= MotorDirection::kMotors || way > 1 || !changes_allowed()) {
        return false;
    }
    if (!host_.set_motor_direction(motor, way == 1)) {
        return false;
    }
    reply.u8(motor);
    reply.u8(way);
    return true;
}

bool SettingsLink::loader() noexcept {
    return changes_allowed() && host_.restart_into_loader();
}

// LOGS: u16 the first wanted. Reply: u16 how many there are in all, u8 how many follow, then
// each one's u32 number and u32 size.
bool SettingsLink::logs(proto::ByteReader& request, proto::ByteWriter& reply) noexcept {
    const std::uint16_t first = request.u16();
    std::array<LogFile, kLogsPerReply> page{};
    const std::optional<std::size_t> total = request.ok() ? host_.logs(first, page) : std::nullopt;
    if (!total) {
        return false;
    }
    const std::size_t here =
        *total > first ? std::min(*total - first, page.size()) : std::size_t{0};
    reply.u16(static_cast<std::uint16_t>(std::min<std::size_t>(*total, 0xFFFF)));
    reply.u8(static_cast<std::uint8_t>(here));
    for (std::size_t i = 0; i < here; ++i) {
        reply.u32(page[i].number);
        reply.u32(page[i].size);
    }
    return true;
}

// LOG_READ: u32 the log's number, u32 where in it. Reply: u32 where, then the bytes from there,
// at most kLogReadBytes: none at its end.
bool SettingsLink::log_read(proto::ByteReader& request, proto::ByteWriter& reply) noexcept {
    const std::uint32_t number = request.u32();
    const std::uint32_t offset = request.u32();
    std::array<std::uint8_t, kLogReadBytes> bytes{};
    const std::optional<std::size_t> n =
        request.ok() ? host_.read_log(number, offset, bytes) : std::nullopt;
    if (!n) {
        return false;
    }
    reply.u32(offset);
    for (std::size_t i = 0; i < *n; ++i) {
        reply.u8(bytes[i]);
    }
    return true;
}

} // namespace fw
