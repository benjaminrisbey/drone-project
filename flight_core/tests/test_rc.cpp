#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <fc/rc.hpp>

using Catch::Matchers::WithinAbs;

// Expected values are worked out from how each function is meant to behave (the formulas
// in its header comment), never copied from what the code returns.

// ---------------------------------------------------------------------------
// clamp_unit
// ---------------------------------------------------------------------------

TEST_CASE("clamp_unit limits values above 1 to 1", "[rc]") {
    CHECK(fc::clamp_unit(1.002F) == 1.F);
    CHECK(fc::clamp_unit(1.1F) == 1.F);
    CHECK(fc::clamp_unit(10.F) == 1.F);
    CHECK(fc::clamp_unit(100.F) == 1.F);
}

TEST_CASE("clamp_unit limits values below -1 to -1", "[rc]") {
    CHECK(fc::clamp_unit(-1.002F) == -1.F);
    CHECK(fc::clamp_unit(-1.1F) == -1.F);
    CHECK(fc::clamp_unit(-10.F) == -1.F);
    CHECK(fc::clamp_unit(-100.F) == -1.F);
}

TEST_CASE("clamp_unit leaves values from -1 to 1 unchanged", "[rc]") {
    CHECK(fc::clamp_unit(0.002F) == 0.002F);
    CHECK(fc::clamp_unit(-0.1F) == -0.1F);
    CHECK(fc::clamp_unit(-0.999F) == -0.999F);
    CHECK(fc::clamp_unit(0.999F) == 0.999F);
    CHECK(fc::clamp_unit(0.F) == 0.F);
    CHECK(fc::clamp_unit(1.F) == 1.F);
    CHECK(fc::clamp_unit(-1.F) == -1.F);
}

// ---------------------------------------------------------------------------
// apply_deadband: (value - deadband) / (1 - deadband) above it, the mirror image below it
// ---------------------------------------------------------------------------

TEST_CASE("deadband turns values inside it into zero", "[rc]") {
    CHECK(fc::apply_deadband(0.499F, 0.5F) == 0.F);
    CHECK(fc::apply_deadband(0.001F, 0.1F) == 0.F);
    CHECK(fc::apply_deadband(-0.001F, 0.1F) == 0.F);
    CHECK(fc::apply_deadband(0.0001F, 0.001F) == 0.F);
    CHECK(fc::apply_deadband(-0.0001F, 0.001F) == 0.F);
    CHECK(fc::apply_deadband(0.F, 0.05F) == 0.F);
}

TEST_CASE("deadband counts its edge as inside", "[rc]") {
    CHECK(fc::apply_deadband(0.05F, 0.05F) == 0.F);
    CHECK(fc::apply_deadband(-0.05F, 0.05F) == 0.F);
    CHECK(fc::apply_deadband(0.5F, 0.5F) == 0.F);
    CHECK(fc::apply_deadband(-0.5F, 0.5F) == 0.F);
}

TEST_CASE("deadband output starts at zero just past the edge", "[rc]") {
    CHECK_THAT(fc::apply_deadband(0.12F, 0.1F), WithinAbs((0.12 - 0.1) / (1 - 0.1), 1e-6));
    CHECK_THAT(fc::apply_deadband(-0.12F, 0.1F), WithinAbs(-(0.12 - 0.1) / (1 - 0.1), 1e-6));
    CHECK_THAT(fc::apply_deadband(0.102F, 0.1F), WithinAbs((0.102 - 0.1) / (1 - 0.1), 1e-6));
    CHECK_THAT(fc::apply_deadband(-0.102F, 0.1F), WithinAbs(-(0.102 - 0.1) / (1 - 0.1), 1e-6));
    // The "jump" bug (values outside the deadband returned as they are) would give 0.06 here.
    CHECK(fc::apply_deadband(0.06F, 0.05F) < 0.02F);
}

TEST_CASE("deadband keeps full stick at full", "[rc]") {
    for (const float deadband : {0.0F, 0.03F, 0.05F, 0.1F, 0.5F}) {
        CAPTURE(deadband);
        CHECK_THAT(fc::apply_deadband(1.F, deadband), WithinAbs(1.0, 1e-6));
        CHECK_THAT(fc::apply_deadband(-1.F, deadband), WithinAbs(-1.0, 1e-6));
    }
}

TEST_CASE("deadband scales the rest of the stick in a straight line", "[rc]") {
    // Halfway between the edge (0.1) and full stick (1) is 0.55: half output.
    CHECK_THAT(fc::apply_deadband(0.55F, 0.1F), WithinAbs(0.5, 1e-6));
    CHECK_THAT(fc::apply_deadband(-0.55F, 0.1F), WithinAbs(-0.5, 1e-6));
    // A quarter and three quarters of the way from the edge (0.2) to full stick.
    CHECK_THAT(fc::apply_deadband(0.4F, 0.2F), WithinAbs(0.25, 1e-6));
    CHECK_THAT(fc::apply_deadband(0.8F, 0.2F), WithinAbs(0.75, 1e-6));
}

TEST_CASE("deadband treats the negative side as a mirror image", "[rc]") {
    for (const float value : {0.07F, 0.3F, 0.66F, 0.95F, 1.F}) {
        CAPTURE(value);
        CHECK(fc::apply_deadband(-value, 0.05F) == -fc::apply_deadband(value, 0.05F));
    }
}

TEST_CASE("a zero deadband leaves values unchanged", "[rc]") {
    CHECK(fc::apply_deadband(0.3F, 0.F) == 0.3F);
    CHECK(fc::apply_deadband(-0.7F, 0.F) == -0.7F);
    CHECK(fc::apply_deadband(0.F, 0.F) == 0.F);
    CHECK(fc::apply_deadband(1.F, 0.F) == 1.F);
}

TEST_CASE("deadband output never goes down as the stick moves up", "[rc]") {
    // Sweep the whole stick from -1 to +1 in steps of 0.01.
    float previous = fc::apply_deadband(-1.F, 0.05F);
    for (int step = -99; step <= 100; ++step) {
        const float value = static_cast<float>(step) / 100.F;
        const float output = fc::apply_deadband(value, 0.05F);
        CAPTURE(value);
        CHECK(output >= previous);
        previous = output;
    }
}

TEST_CASE("deadband output stays from -1 to 1", "[rc]") {
    for (int step = -100; step <= 100; ++step) {
        const float value = static_cast<float>(step) / 100.F;
        const float output = fc::apply_deadband(value, 0.05F);
        CAPTURE(value);
        CHECK(output <= 1.F);
        CHECK(output >= -1.F);
    }
}

// ---------------------------------------------------------------------------
// apply_expo: value * (1 - expo) + value^3 * expo
// ---------------------------------------------------------------------------

TEST_CASE("zero expo leaves the stick unchanged", "[rc]") {
    CHECK(fc::apply_expo(0.3F, 0.F) == 0.3F);
    CHECK(fc::apply_expo(-0.7F, 0.F) == -0.7F);
    CHECK(fc::apply_expo(1.F, 0.F) == 1.F);
    CHECK(fc::apply_expo(-1.F, 0.F) == -1.F);
}

TEST_CASE("full expo cubes the stick", "[rc]") {
    CHECK_THAT(fc::apply_expo(0.5F, 1.F), WithinAbs(0.125, 1e-6));
    CHECK_THAT(fc::apply_expo(-0.5F, 1.F), WithinAbs(-0.125, 1e-6));
    CHECK_THAT(fc::apply_expo(0.2F, 1.F), WithinAbs(0.008, 1e-6));
}

TEST_CASE("expo blends between straight and cubed", "[rc]") {
    CHECK_THAT(fc::apply_expo(0.5F, 0.6F), WithinAbs((0.5 * 0.4) + (0.125 * 0.6), 1e-6));
    CHECK_THAT(fc::apply_expo(0.5F, 0.3F), WithinAbs((0.5 * 0.7) + (0.125 * 0.3), 1e-6));
    CHECK_THAT(fc::apply_expo(-0.8F, 0.4F), WithinAbs((-0.8 * 0.6) + (-0.512 * 0.4), 1e-6));
}

TEST_CASE("expo keeps full stick at full", "[rc]") {
    for (const float expo : {0.F, 0.3F, 0.6F, 1.F}) {
        CAPTURE(expo);
        CHECK_THAT(fc::apply_expo(1.F, expo), WithinAbs(1.0, 1e-6));
        CHECK_THAT(fc::apply_expo(-1.F, expo), WithinAbs(-1.0, 1e-6));
    }
}

TEST_CASE("expo keeps a centred stick at zero", "[rc]") {
    for (const float expo : {0.F, 0.3F, 0.6F, 1.F}) {
        CAPTURE(expo);
        CHECK(fc::apply_expo(0.F, expo) == 0.F);
    }
}

TEST_CASE("expo makes the middle of the stick gentler", "[rc]") {
    CHECK(fc::apply_expo(0.5F, 0.6F) < 0.5F);
    CHECK(fc::apply_expo(0.2F, 0.3F) < 0.2F);
    CHECK(fc::apply_expo(0.2F, 0.3F) > 0.F); // gentler, but still the same way
    CHECK(fc::apply_expo(-0.5F, 0.6F) > -0.5F);
}

TEST_CASE("expo keeps the stick's sign", "[rc]") {
    for (const float value : {0.1F, 0.25F, 0.5F, 0.9F}) {
        CAPTURE(value);
        CHECK(fc::apply_expo(-value, 0.4F) == -fc::apply_expo(value, 0.4F));
    }
}

TEST_CASE("expo output never goes down as the stick moves up", "[rc]") {
    for (const float expo : {0.3F, 1.F}) {
        float previous = fc::apply_expo(-1.F, expo);
        for (int step = -99; step <= 100; ++step) {
            const float value = static_cast<float>(step) / 100.F;
            const float output = fc::apply_expo(value, expo);
            CAPTURE(expo, value);
            CHECK(output >= previous);
            previous = output;
        }
    }
}

TEST_CASE("expo output stays from -1 to 1", "[rc]") {
    // A float sum can land a hair past 1 (0.7 + 0.3), hence the tiny allowance.
    for (int step = -100; step <= 100; ++step) {
        const float value = static_cast<float>(step) / 100.F;
        const float output = fc::apply_expo(value, 0.3F);
        CAPTURE(value);
        CHECK(output <= 1.F + 1e-6F);
        CHECK(output >= -1.F - 1e-6F);
    }
}

// ---------------------------------------------------------------------------
// stick_to_command: clamp, then deadband, then expo
// ---------------------------------------------------------------------------

TEST_CASE("stick command clamps the raw reading first", "[rc]") {
    CHECK_THAT(fc::stick_to_command(1.08F, 0.05F, 0.3F), WithinAbs(1.0, 1e-6));
    CHECK_THAT(fc::stick_to_command(-1.2F, 0.05F, 0.3F), WithinAbs(-1.0, 1e-6));
    CHECK_THAT(fc::stick_to_command(5.F, 0.1F, 1.F), WithinAbs(1.0, 1e-6));
}

TEST_CASE("stick command gives zero for a stick resting in the deadband", "[rc]") {
    CHECK(fc::stick_to_command(0.03F, 0.05F, 0.3F) == 0.F);
    CHECK(fc::stick_to_command(-0.04F, 0.05F, 0.7F) == 0.F);
    CHECK(fc::stick_to_command(0.F, 0.05F, 0.3F) == 0.F);
}

TEST_CASE("stick command applies the deadband before expo", "[rc]") {
    // Deadband first: -0.55 becomes (-0.55 + 0.05) / 0.95, then expo 0.4 bends that.
    // The other order would give about -0.3648 instead of about -0.3741.
    const double after_deadband = (-0.55 + 0.05) / (1 - 0.05);
    const double expected =
        (after_deadband * (1 - 0.4)) + (after_deadband * after_deadband * after_deadband * 0.4);
    CHECK_THAT(fc::stick_to_command(-0.55F, 0.05F, 0.4F), WithinAbs(expected, 1e-6));
}

TEST_CASE("stick command with no deadband and no expo only clamps", "[rc]") {
    CHECK(fc::stick_to_command(0.4F, 0.F, 0.F) == 0.4F);
    CHECK(fc::stick_to_command(-0.65F, 0.F, 0.F) == -0.65F);
    CHECK(fc::stick_to_command(1.3F, 0.F, 0.F) == 1.F);
}

TEST_CASE("stick command keeps the stick's sign", "[rc]") {
    for (const float raw : {0.2F, 0.5F, 0.8F, 1.2F}) {
        CAPTURE(raw);
        CHECK(fc::stick_to_command(-raw, 0.05F, 0.3F) == -fc::stick_to_command(raw, 0.05F, 0.3F));
    }
}
