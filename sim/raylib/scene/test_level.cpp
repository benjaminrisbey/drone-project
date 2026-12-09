#include "scene/test_level.hpp"

#include <cmath>
#include <cstddef>
#include <numbers>

namespace sim {

std::vector<Gate> test_level_gates() {
    // An oval 24 m long (north) and 16 m wide (east), entered heading north at its west side.
    constexpr int kCount = 6;
    constexpr float kHalfLengthM = 12.0F;
    constexpr float kHalfWidthM = 8.0F;
    constexpr float kCentreNorthM = 8.0F;
    std::vector<Gate> gates;
    gates.reserve(kCount);
    for (int i = 0; i < kCount; ++i) {
        const float a = 2.0F * std::numbers::pi_v<float> * static_cast<float>(i) / kCount;
        gates.push_back({
            .centre_m = {.x = kCentreNorthM + (kHalfLengthM * std::sin(a)),
                         .y = kHalfWidthM - (kHalfWidthM * std::cos(a)),
                         .z = 0.0F},
            .heading_rad = std::atan2(kHalfWidthM * std::sin(a), kHalfLengthM * std::cos(a)),
        });
    }
    return gates;
}

std::vector<Triangle> gate_triangles(const std::vector<Gate>& gates) {
    // A box's corners are numbered by bits: 1 along, 2 right, 4 up. Its six faces, two triangles
    // each.
    constexpr std::array<std::array<std::size_t, 3>, 12> kFaces{{
        {0, 2, 6},
        {0, 6, 4}, // back
        {1, 5, 7},
        {1, 7, 3}, // front
        {0, 4, 5},
        {0, 5, 1}, // left
        {2, 3, 7},
        {2, 7, 6}, // right
        {0, 1, 3},
        {0, 3, 2}, // bottom
        {4, 6, 7},
        {4, 7, 5}, // top
    }};
    std::vector<Triangle> triangles;
    triangles.reserve(gates.size() * kGateBoxes.size() * kFaces.size());
    for (const Gate& g : gates) {
        const fc::Vec3 along{.x = std::cos(g.heading_rad), .y = std::sin(g.heading_rad), .z = 0.0F};
        const fc::Vec3 right{
            .x = -std::sin(g.heading_rad), .y = std::cos(g.heading_rad), .z = 0.0F};
        const fc::Vec3 up{.x = 0.0F, .y = 0.0F, .z = -1.0F};
        for (const GateBox& box : kGateBoxes) {
            std::array<fc::Vec3, 8> corner{};
            for (std::size_t c = 0; c < corner.size(); ++c) {
                const float x = box.centre.x + ((c & 1U) != 0 ? box.half.x : -box.half.x);
                const float y = box.centre.y + ((c & 2U) != 0 ? box.half.y : -box.half.y);
                const float z = box.centre.z + ((c & 4U) != 0 ? box.half.z : -box.half.z);
                corner[c] = g.centre_m + (along * x) + (right * y) + (up * z);
            }
            for (const auto& f : kFaces) {
                triangles.push_back({corner[f[0]], corner[f[1]], corner[f[2]]});
            }
        }
    }
    return triangles;
}

} // namespace sim
