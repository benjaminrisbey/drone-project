#include "sim/world.hpp"

#include <fc/vec3.hpp>

#include <algorithm>
#include <cmath>

namespace sim {

namespace {

// Triangles this close to the ground, lying flat, are the floor.
constexpr float kFloorToleranceM = 0.01F;

// Each grid axis's cell index is packed into 21 bits, offset so negative indices fit.
constexpr int kCellBits = 21;
constexpr int kCellOffset = 1 << (kCellBits - 1);
constexpr std::uint64_t kCellMask = (std::uint64_t{1} << kCellBits) - 1;

// A corner can touch two or three surfaces at once: settle them one at a time.
constexpr int kMaxContactsPerStep = 4;

bool is_floor(const Triangle& t) noexcept {
    return std::fabs(t.a.z) < kFloorToleranceM && std::fabs(t.b.z) < kFloorToleranceM &&
           std::fabs(t.c.z) < kFloorToleranceM;
}

// One grid cell's key: its three indices packed into one number.
std::uint64_t cell_key(int x, int y, int z) noexcept {
    const auto pack = [](int v) { return static_cast<std::uint64_t>(v + kCellOffset) & kCellMask; };
    return (pack(x) << (2 * kCellBits)) | (pack(y) << kCellBits) | pack(z);
}

// The point of the line from `from` to `to` nearest to p. The two may be the same point.
fc::Vec3 closest_on_side(fc::Vec3 from, fc::Vec3 to, fc::Vec3 p) noexcept {
    const fc::Vec3 along = to - from;
    const float length_squared = fc::dot(along, along);
    if (length_squared <= 0.0F) {
        return from;
    }
    return from + (along * std::clamp(fc::dot(p - from, along) / length_squared, 0.0F, 1.0F));
}

} // namespace

bool has_area(const Triangle& t) noexcept {
    const fc::Vec3 across = fc::cross(t.b - t.a, t.c - t.a); // twice the area long
    return fc::dot(across, across) > 0.0F;
}

// Real-Time Collision Detection (Ericson), section 5.1.5: find which region of the triangle
// (a corner, an edge or the face) p projects onto, using the barycentric coordinates.
fc::Vec3 closest_point(const Triangle& t, fc::Vec3 p) noexcept {
    if (!has_area(t)) {
        // A line or a point, which the method below would divide by nothing for: the nearest
        // point of its three sides, each of which is safe by itself.
        fc::Vec3 nearest = closest_on_side(t.a, t.b, p);
        for (const fc::Vec3 other : {closest_on_side(t.b, t.c, p), closest_on_side(t.c, t.a, p)}) {
            if (fc::length(p - other) < fc::length(p - nearest)) {
                nearest = other;
            }
        }
        return nearest;
    }
    const fc::Vec3 ab = t.b - t.a;
    const fc::Vec3 ac = t.c - t.a;
    const fc::Vec3 ap = p - t.a;
    const float d1 = fc::dot(ab, ap);
    const float d2 = fc::dot(ac, ap);
    if (d1 <= 0.0F && d2 <= 0.0F) {
        return t.a;
    }
    const fc::Vec3 bp = p - t.b;
    const float d3 = fc::dot(ab, bp);
    const float d4 = fc::dot(ac, bp);
    if (d3 >= 0.0F && d4 <= d3) {
        return t.b;
    }
    const float vc = (d1 * d4) - (d3 * d2);
    if (vc <= 0.0F && d1 >= 0.0F && d3 <= 0.0F) {
        return t.a + (ab * (d1 / (d1 - d3)));
    }
    const fc::Vec3 cp = p - t.c;
    const float d5 = fc::dot(ab, cp);
    const float d6 = fc::dot(ac, cp);
    if (d6 >= 0.0F && d5 <= d6) {
        return t.c;
    }
    const float vb = (d5 * d2) - (d1 * d6);
    if (vb <= 0.0F && d2 >= 0.0F && d6 <= 0.0F) {
        return t.a + (ac * (d2 / (d2 - d6)));
    }
    const float va = (d3 * d6) - (d5 * d4);
    if (va <= 0.0F && (d4 - d3) >= 0.0F && (d5 - d6) >= 0.0F) {
        return t.b + ((t.c - t.b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    const float denom = 1.0F / (va + vb + vc);
    return t.a + (ab * (vb * denom)) + (ac * (vc * denom));
}

World::World(const std::vector<Triangle>& triangles, float cell_m) : cell_m_(cell_m) {
    for (const Triangle& t : triangles) {
        // A triangle with no area has no face to hit, and no way out to push the quad along.
        if (is_floor(t) || !has_area(t)) {
            continue;
        }
        const auto index = static_cast<std::uint32_t>(triangles_.size());
        triangles_.push_back(t);
        // Into every cell its bounding box touches.
        const int x0 = cell_of(std::min({t.a.x, t.b.x, t.c.x}));
        const int x1 = cell_of(std::max({t.a.x, t.b.x, t.c.x}));
        const int y0 = cell_of(std::min({t.a.y, t.b.y, t.c.y}));
        const int y1 = cell_of(std::max({t.a.y, t.b.y, t.c.y}));
        const int z0 = cell_of(std::min({t.a.z, t.b.z, t.c.z}));
        const int z1 = cell_of(std::max({t.a.z, t.b.z, t.c.z}));
        for (int x = x0; x <= x1; ++x) {
            for (int y = y0; y <= y1; ++y) {
                for (int z = z0; z <= z1; ++z) {
                    cells_[cell_key(x, y, z)].push_back(index);
                }
            }
        }
    }
}

bool World::empty() const noexcept {
    return triangles_.empty();
}

std::size_t World::size() const noexcept {
    return triangles_.size();
}

int World::cell_of(float metres) const noexcept {
    return static_cast<int>(std::floor(metres / cell_m_));
}

std::optional<Contact> World::deepest_contact(fc::Vec3 centre, float radius_m) const {
    // The triangles in the cells the sphere's bounding box touches, each tested once.
    std::vector<std::uint32_t> nearby;
    for (int x = cell_of(centre.x - radius_m); x <= cell_of(centre.x + radius_m); ++x) {
        for (int y = cell_of(centre.y - radius_m); y <= cell_of(centre.y + radius_m); ++y) {
            for (int z = cell_of(centre.z - radius_m); z <= cell_of(centre.z + radius_m); ++z) {
                const auto cell = cells_.find(cell_key(x, y, z));
                if (cell != cells_.end()) {
                    nearby.insert(nearby.end(), cell->second.begin(), cell->second.end());
                }
            }
        }
    }
    std::ranges::sort(nearby);
    const auto [first, last] = std::ranges::unique(nearby);
    nearby.erase(first, last);

    // Every contact is deeper than 0, so a depth of 0 means none found yet.
    Contact deepest{};
    for (const std::uint32_t i : nearby) {
        const Triangle& t = triangles_[i];
        const fc::Vec3 away = centre - closest_point(t, centre);
        const float distance = fc::length(away);
        // Written this way round so that a distance that isn't a number is no contact either.
        if (!(distance < radius_m)) {
            continue;
        }
        const float depth = radius_m - distance;
        if (depth <= deepest.depth_m) {
            continue;
        }
        // Centred exactly on the surface there is no "away": use the face's normal.
        const fc::Vec3 normal =
            distance > 1e-6F ? away / distance : fc::normalized(fc::cross(t.b - t.a, t.c - t.a));
        deepest = Contact{.normal = normal, .depth_m = depth};
    }
    if (deepest.depth_m > 0.0F) {
        return deepest;
    }
    return std::nullopt;
}

std::optional<HardHit> collide(QuadState& s, const QuadParams& p, const Surfaces& surfaces,
                               float dt, float radius_m) {
    std::optional<HardHit> hardest;
    for (int i = 0; i < kMaxContactsPerStep; ++i) {
        const std::optional<Contact> contact = surfaces.deepest_contact(s.position_m, radius_m);
        if (!contact) {
            break;
        }
        move(s, contact->normal * std::max(contact->depth_m - kContactSlopM, 0.0F));
        const float into_mps = -fc::dot(s.velocity_mps, contact->normal);
        hardest = harder(hardest, hard_hit(HardHit::What::Surface, into_mps));
        bounce(s, p, contact->normal, radius_m, dt);
    }
    return hardest;
}

bool within(const Bounds& b, fc::Vec3 position) noexcept {
    return position.x >= b.north_min_m && position.x <= b.north_max_m &&
           position.y >= b.east_min_m && position.y <= b.east_max_m;
}

Bounds bounds_of(std::span<const Triangle> triangles) noexcept {
    if (triangles.empty()) {
        return Bounds{};
    }
    const fc::Vec3 first = triangles.front().a;
    Bounds b{.north_min_m = first.x,
             .north_max_m = first.x,
             .east_min_m = first.y,
             .east_max_m = first.y};
    for (const Triangle& t : triangles) {
        for (const fc::Vec3& p : {t.a, t.b, t.c}) {
            b.north_min_m = std::min(b.north_min_m, p.x);
            b.north_max_m = std::max(b.north_max_m, p.x);
            b.east_min_m = std::min(b.east_min_m, p.y);
            b.east_max_m = std::max(b.east_max_m, p.y);
        }
    }
    return b;
}

} // namespace sim
