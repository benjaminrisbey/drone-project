#include <catch2/catch_test_macros.hpp>
#include <fw/start_up.hpp>

TEST_CASE("With nothing noted, nothing failed and arming isn't blocked") {
    const fw::StartUp started;
    CHECK(started.failed() == 0);
    CHECK_FALSE(started.blocks_arming());
    CHECK(started.saved_settings == fw::SettingsLoad::Nothing);
}

TEST_CASE("A part that started leaves no mark, and note() hands back what it was given") {
    fw::StartUp started;
    CHECK(started.note(fw::StartUpPart::Imu, true));
    CHECK_FALSE(started.note(fw::StartUpPart::Battery, false));
    CHECK_FALSE(started.failed(fw::StartUpPart::Imu));
    CHECK(started.failed(fw::StartUpPart::Battery));
    CHECK(started.failed() == 0x0008);
}

TEST_CASE("A part that failed stays failed, whatever is noted of it after") {
    fw::StartUp started;
    started.note(fw::StartUpPart::ReceiverPort, false);
    started.note(fw::StartUpPart::ReceiverPort, true);
    CHECK(started.failed(fw::StartUpPart::ReceiverPort));
}

TEST_CASE("Each part has the bit the settings link's page gives it") {
    const auto bit_of = [](fw::StartUpPart part) {
        fw::StartUp started;
        started.note(part, false);
        return started.failed();
    };
    CHECK(bit_of(fw::StartUpPart::Motors) == 0x01);
    CHECK(bit_of(fw::StartUpPart::SettingsPort) == 0x02);
    CHECK(bit_of(fw::StartUpPart::ReceiverPort) == 0x04);
    CHECK(bit_of(fw::StartUpPart::Battery) == 0x08);
    CHECK(bit_of(fw::StartUpPart::ImuBus) == 0x10);
    CHECK(bit_of(fw::StartUpPart::Imu) == 0x20);
    CHECK(bit_of(fw::StartUpPart::ImuInterrupt) == 0x40);
    CHECK(bit_of(fw::StartUpPart::Clock) == 0x80);
}

TEST_CASE("Only the motor outputs and the clock block arming by themselves") {
    for (std::uint8_t part = 0; part < fw::kStartUpParts; ++part) {
        fw::StartUp started;
        started.note(static_cast<fw::StartUpPart>(part), false);
        const bool blocks = static_cast<fw::StartUpPart>(part) == fw::StartUpPart::Motors ||
                            static_cast<fw::StartUpPart>(part) == fw::StartUpPart::Clock;
        CHECK(started.blocks_arming() == blocks);
    }
}

TEST_CASE("Saved settings found damaged block arming, until a save has worked") {
    fw::StartUp started;
    started.saved_settings = fw::SettingsLoad::Damaged;
    CHECK(started.settings_lost());
    CHECK(started.blocks_arming());
    CHECK(started.failed() == 0); // not a part that didn't start
    started.note_saved();
    CHECK_FALSE(started.settings_lost());
    CHECK_FALSE(started.blocks_arming());
    // What this start found is still what STARTUP tells.
    CHECK(started.saved_settings == fw::SettingsLoad::Damaged);
}

TEST_CASE("Only damaged settings count as lost: nothing saved, or another list's, still arms") {
    for (const fw::SettingsLoad load : {fw::SettingsLoad::Loaded, fw::SettingsLoad::Nothing,
                                        fw::SettingsLoad::OtherList, fw::SettingsLoad::Partly}) {
        fw::StartUp started;
        started.saved_settings = load;
        CHECK_FALSE(started.settings_lost());
        CHECK_FALSE(started.blocks_arming());
    }
}

TEST_CASE("A save doesn't make up for a part that didn't start") {
    fw::StartUp started;
    started.note(fw::StartUpPart::Motors, false);
    started.saved_settings = fw::SettingsLoad::Damaged;
    started.note_saved();
    CHECK(started.blocks_arming());
}

TEST_CASE("With nothing noted, the cause of the restart is unknown") {
    CHECK(fw::StartUp{}.restarted_by == fw::ResetCause::Unknown);
    CHECK(fw::reset_cause({}) == fw::ResetCause::Unknown);
}

TEST_CASE("Each of the chip's reset flags alone is its own cause") {
    CHECK(fw::reset_cause({.power_on = true}) == fw::ResetCause::PowerOn);
    CHECK(fw::reset_cause({.brown_out = true}) == fw::ResetCause::BrownOut);
    CHECK(fw::reset_cause({.pin = true}) == fw::ResetCause::ResetPin);
    CHECK(fw::reset_cause({.software = true}) == fw::ResetCause::Software);
    CHECK(fw::reset_cause({.watchdog = true}) == fw::ResetCause::Watchdog);
}

TEST_CASE("With several flags set, the one that says the most is the cause") {
    // As the chip sets them: every reset pulls the pin, and power coming on ends a brown-out.
    CHECK(fw::reset_cause({.power_on = true, .brown_out = true, .pin = true}) ==
          fw::ResetCause::PowerOn);
    CHECK(fw::reset_cause({.brown_out = true, .pin = true}) == fw::ResetCause::BrownOut);
    CHECK(fw::reset_cause({.pin = true, .software = true}) == fw::ResetCause::Software);
    CHECK(fw::reset_cause({.pin = true, .watchdog = true}) == fw::ResetCause::Watchdog);
    // Flags left from resets before, never cleared: the watchdog's is the one to hear of.
    CHECK(fw::reset_cause({.power_on = true,
                           .brown_out = true,
                           .pin = true,
                           .software = true,
                           .watchdog = true}) == fw::ResetCause::Watchdog);
}

TEST_CASE("The causes have the numbers the settings link's page gives them") {
    CHECK(static_cast<int>(fw::ResetCause::Unknown) == 0);
    CHECK(static_cast<int>(fw::ResetCause::PowerOn) == 1);
    CHECK(static_cast<int>(fw::ResetCause::ResetPin) == 2);
    CHECK(static_cast<int>(fw::ResetCause::Software) == 3);
    CHECK(static_cast<int>(fw::ResetCause::Watchdog) == 4);
    CHECK(static_cast<int>(fw::ResetCause::BrownOut) == 5);
}
