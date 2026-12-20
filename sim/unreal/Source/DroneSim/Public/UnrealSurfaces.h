#pragma once

// What the quad hits in an Unreal level: the level's own collision, so the quad hits what you
// see. The simulation asks for the deepest overlap of the quad's ball and the floor under it
// (sim::Surfaces); this answers with a sphere overlap on the Drone collision channel, then the
// depth and direction of the overlap with each thing the ball touches, tested against its
// triangles (complex collision) where it has them. Floors are whatever the ball touches whose way
// out points within 45 degrees of up: the quad stands on them as on the ground
// (sim/core/include/sim/surfaces.hpp).
//
// Everything solid blocks the Drone channel unless it's set to ignore it, as grass and cables are:
// the quad flies through those. The trees and plants ignore it too, and are FLevelTrees' to answer
// for: their wood's overlaps are added to the level's, and their leaves are the foliage.
// Runs on the game thread, where the steps run. Nothing here allocates once play has begun.

#include "CoreMinimal.h"
#include "Engine/EngineTypes.h"
#include "LevelTrees.h"
#include "UObject/WeakObjectPtr.h"

THIRD_PARTY_INCLUDES_START
#include "sim/surfaces.hpp"
THIRD_PARTY_INCLUDES_END

#include <optional>

struct FOverlapResult;

// The quad's collision channel, "Drone" in Config/DefaultEngine.ini.
inline constexpr ECollisionChannel ECC_Drone = ECC_GameTraceChannel1;

// A position in the simulation's world frame (metres) as one in Unreal's (centimetres).
FVector ToUnrealCm(fc::Vec3 PositionM);

// An overlap DepthCm deep whose way out, from the surface towards the ball's centre, is Way (a unit
// vector in Unreal's frame).
sim::Contact ContactFrom(const FVector& Way, double DepthCm);

class DRONESIM_API FUnrealSurfaces final : public sim::Surfaces {
public:
    explicit FUnrealSurfaces(const UWorld& InWorld);
    ~FUnrealSurfaces() override;
    FUnrealSurfaces(const FUnrealSurfaces&) = delete;
    FUnrealSurfaces& operator=(const FUnrealSurfaces&) = delete;
    FUnrealSurfaces(FUnrealSurfaces&&) = delete;
    FUnrealSurfaces& operator=(FUnrealSurfaces&&) = delete;

    // The deepest overlap with anything but a floor (sim::deepest_wall).
    [[nodiscard]] std::optional<sim::Contact> deepest_contact(fc::Vec3 Centre,
                                                              float RadiusM) const override;

    // The highest floor the ball touches, tested 2 cm higher up than Centre (so a thin floor the
    // quad stands on is always below the test, never cut through by it), and kept 1 mm below the
    // quad: then, standing on it, the ball's centre is on the floor's upper side and the floor
    // counts as a floor, not a wall.
    [[nodiscard]] std::optional<sim::Floor> floor_under(fc::Vec3 Centre,
                                                        float RadiusM) const override;

    // How thick the foliage is at Centre: FLevelTrees::Foliage.
    [[nodiscard]] float foliage(fc::Vec3 Centre, float RadiusM) const override;

    // Every overlap a ball of RadiusM at Centre (world frame, metres) has with the level, one for
    // each thing it touches and one for each triangle of wood, into Out.
    void Overlaps(fc::Vec3 Centre, float RadiusM, TArray<sim::Contact>& Out) const;

    // How far floor_under tests above the ball, and keeps the quad above a floor.
    static constexpr float FloorTestLiftM = 0.02F;
    static constexpr float FloorGapM = 0.001F;

    // The level's trees and plants.
    FLevelTrees& Trees() {
        return LevelTrees;
    }
    const FLevelTrees& Trees() const {
        return LevelTrees;
    }

private:
    TWeakObjectPtr<const UWorld> World;
    // Kept between calls, so the steps (8000 a second) don't allocate.
    mutable TArray<FOverlapResult> Hits;
    mutable TArray<sim::Contact> Contacts;

    FLevelTrees LevelTrees;
};
