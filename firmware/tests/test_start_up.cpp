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
}

TEST_CASE("Only the motor outputs block arming by themselves") {
    for (std::uint8_t part = 0; part < fw::kStartUpParts; ++part) {
        fw::StartUp started;
        started.note(static_cast<fw::StartUpPart>(part), false);
        CHECK(started.blocks_arming() == (part == 0));
    }
}
