#include <catch2/catch_test_macros.hpp>

#include <fc/quad_layout.hpp>

#include <cmath>
#include <cstddef>

// The table every motor calculation is built from: Betaflight's order (1 rear right, 2 front
// right, 3 rear left, 4 front left) with its default "props in" spin directions (1 and 4
// clockwise seen from above). Index 0 is motor 1.

TEST_CASE("motor layout puts the motors in Betaflight's order", "[motor layout]") {
    CHECK(fc::kQuadX[0].forward == -1.0F); // 1 rear right
    CHECK(fc::kQuadX[0].right == 1.0F);
    CHECK(fc::kQuadX[1].forward == 1.0F); // 2 front right
    CHECK(fc::kQuadX[1].right == 1.0F);
    CHECK(fc::kQuadX[2].forward == -1.0F); // 3 rear left
    CHECK(fc::kQuadX[2].right == -1.0F);
    CHECK(fc::kQuadX[3].forward == 1.0F); // 4 front left
    CHECK(fc::kQuadX[3].right == -1.0F);
}

TEST_CASE("motor layout spins props in: motors 1 and 4 clockwise, 2 and 3 anticlockwise",
          "[motor layout]") {
    CHECK(fc::kQuadX[0].spin == 1.0F);
    CHECK(fc::kQuadX[3].spin == 1.0F);
    CHECK(fc::kQuadX[1].spin == -1.0F);
    CHECK(fc::kQuadX[2].spin == -1.0F);
}

TEST_CASE("motor layout has each diagonal pair spinning the same way", "[motor layout]") {
    // Motors 1 and 4, and 2 and 3, are diagonal. Their props' drag torques cancel the other pair's,
    // so four equal thrusts give no yaw.
    CHECK(fc::kQuadX[0].spin == fc::kQuadX[3].spin);
    CHECK(fc::kQuadX[1].spin == fc::kQuadX[2].spin);
    float total_spin = 0.0F;
    for (const fc::MotorPlacement& m : fc::kQuadX) {
        total_spin += m.spin;
    }
    CHECK(total_spin == 0.0F);
}

TEST_CASE("motor layout is symmetric: as many motors front as rear, right as left",
          "[motor layout]") {
    float forward = 0.0F;
    float right = 0.0F;
    for (const fc::MotorPlacement& m : fc::kQuadX) {
        forward += m.forward;
        right += m.right;
    }
    CHECK(forward == 0.0F);
    CHECK(right == 0.0F);
}

TEST_CASE("motor layout places every motor at 45 degrees, one unit along each axis",
          "[motor layout]") {
    for (std::size_t i = 0; i < fc::kQuadX.size(); ++i) {
        CAPTURE(i);
        CHECK(std::fabs(fc::kQuadX[i].forward) == 1.0F);
        CHECK(std::fabs(fc::kQuadX[i].right) == 1.0F);
        CHECK(std::fabs(fc::kQuadX[i].spin) == 1.0F);
    }
}
