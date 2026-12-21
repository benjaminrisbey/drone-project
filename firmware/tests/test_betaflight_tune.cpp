// The Lucid H7's Betaflight tune as our settings (firmware/bsp/lucid_h7/betaflight-tune.txt),
// which the settings page loads. Each value is checked against Betaflight's own numbers, worked
// through its scales here, so a slip in the file shows; and each name against the settings the
// firmware has, so the file can't go stale when a setting is renamed.

#include <fw/settings.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cstddef>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

// Betaflight's scales (flight/pid.h), and its PID sum into the mixer.
constexpr double kPtermScale = 0.032029;
constexpr double kItermScale = 0.244381;
constexpr double kDtermScale = 0.000529;
constexpr double kFeedforwardScale = 0.013754 * 0.01; // F is a percentage
constexpr double kMixerScaling = 1000.0;

// The file's settings, as the settings page reads them: `name = value`, # for a comment.
std::map<std::string, double> load_tune() {
    std::ifstream file{DRONE_BETAFLIGHT_TUNE};
    if (!file) {
        throw std::runtime_error("can't open " DRONE_BETAFLIGHT_TUNE);
    }
    std::map<std::string, double> tune;
    std::string line;
    while (std::getline(file, line)) {
        const auto equals = line.find('=');
        if (line.empty() || line[0] == '#' || equals == std::string::npos) {
            continue;
        }
        std::istringstream name{line.substr(0, equals)};
        std::string trimmed;
        name >> trimmed;
        tune[trimmed] = std::stod(line.substr(equals + 1));
    }
    return tune;
}

std::optional<std::size_t> setting_index(const std::string& name) {
    for (std::size_t i = 0; i < fw::setting_count(); ++i) {
        if (fw::setting_info(i)->name == name) {
            return i;
        }
    }
    return std::nullopt;
}

} // namespace

TEST_CASE("The Betaflight tune names only settings the firmware has, each inside its limits") {
    const auto tune = load_tune();
    REQUIRE(tune.size() == 33);
    for (const auto& [name, value] : tune) {
        INFO(name);
        const auto index = setting_index(name);
        REQUIRE(index);
        const auto info = fw::setting_info(*index);
        CHECK(value >= static_cast<double>(info->lowest));
        CHECK(value <= static_cast<double>(info->highest));
    }
}

// Catch2's checks count as branches for clang-tidy's complexity measure: this test is a list.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_CASE("The Betaflight tune is Betaflight's default PIDs, through Betaflight's scales") {
    using Catch::Matchers::WithinRel;
    const auto tune = load_tune();
    // Rounded to three figures in the file: within 1 %.
    const auto check = [&tune](const char* name, double betaflight, double scale) {
        INFO(name);
        CHECK_THAT(tune.at(name), WithinRel(betaflight * scale / kMixerScaling, 0.01));
    };
    check("rates.roll.kp", 45, kPtermScale);
    check("rates.pitch.kp", 47, kPtermScale);
    check("rates.yaw.kp", 45, kPtermScale);
    check("rates.roll.ki", 80, kItermScale);
    check("rates.pitch.ki", 84, kItermScale);
    check("rates.yaw.ki", 80, kItermScale);
    check("rates.roll.kd", 30, kDtermScale);
    check("rates.pitch.kd", 34, kDtermScale);
    CHECK(tune.at("rates.yaw.kd") == 0.0);

    // pidsum_limit 500 and pidsum_limit_yaw 400, and the I term held within 80 % of them.
    CHECK(tune.at("rates.roll.output_limit") == 0.5);
    CHECK(tune.at("rates.pitch.output_limit") == 0.5);
    CHECK(tune.at("rates.yaw.output_limit") == 0.4);
    CHECK_THAT(tune.at("rates.roll.i_limit"), WithinRel(0.8 * 0.5, 1e-9));
    CHECK_THAT(tune.at("rates.pitch.i_limit"), WithinRel(0.8 * 0.5, 1e-9));
    CHECK_THAT(tune.at("rates.yaw.i_limit"), WithinRel(0.8 * 0.4, 1e-9));

    // Half of F 120, 125 and 120 (the file says why half).
    check("rates.roll.kf", 0.5 * 120, kFeedforwardScale);
    check("rates.pitch.kf", 0.5 * 125, kFeedforwardScale);
    check("rates.yaw.kf", 0.5 * 120, kFeedforwardScale);

    // iterm_relax_cutoff 15; tpa_rate 65, a percentage; tpa_breakpoint 1350, a throttle from
    // 1000 to 2000; rc_smoothing_auto_factor 30.
    CHECK(tune.at("rates.iterm_relax_cutoff_hz") == 15.0);
    CHECK(tune.at("rates.tpa_rate") == 65 / 100.0);
    CHECK_THAT(tune.at("rates.tpa_breakpoint"), WithinRel((1350 - 1000) / 1000.0, 1e-9));
    CHECK(tune.at("sticks.smoothing_factor") == 30.0);

    // Angle strength 50 is 50 / 10 deg/s per degree (pid_init.c), and angle_limit is 60.
    CHECK(tune.at("angle.kp") == 5.0);
    CHECK(tune.at("angle.max_tilt_deg") == 60.0);

    // Actual rates (fc/controlrate_profile.c): rc_rate 7 and rates 67, each times 10 deg/s, and
    // rc_expo 0 out of 100.
    for (const char* axis : {"roll", "pitch", "yaw"}) {
        INFO(axis);
        CHECK(tune.at(std::string{"rates.center_dps."} + axis) == 7 * 10.0);
        CHECK(tune.at(std::string{"rates.max_rate_dps."} + axis) == 67 * 10.0);
        CHECK(tune.at(std::string{"rates.expo."} + axis) == 0 / 100.0);
    }
}
